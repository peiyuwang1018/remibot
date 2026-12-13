#include "sources.hpp"
#include "recovery.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <sys/resource.h>
#include <thread>
#include <unistd.h>

namespace remibot
{
using Diagnostic = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Compressed = sensor_msgs::msg::CompressedImage;
using Values = std::map<std::string, std::string>;
namespace
{
constexpr std::array<const char *, count> channels{
  "color", "depth", "aligned_depth", "left_ir", "right_ir", "rectified", "ai"};
constexpr std::array<const char *, count> image_names{
  "image_raw", "image", "image", "image_raw", "image_raw", "image_rect", "image_raw"};

Status describe(const std::string & name, const Values & values, bool warning = false)
{
  Status s;
  s.name = name;
  s.level = warning ? Status::WARN : Status::OK;
  s.message = warning ? "Check stream health" : "OK";
  for (const auto & field : values) {
    diagnostic_msgs::msg::KeyValue item;
    item.key = field.first;
    item.value = field.second;
    s.values.push_back(std::move(item));
  }
  return s;
}
Ns ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<Ns>(t.sec) * 1000000000 + t.nanosec;
}
double percentile(std::deque<double> values, double p)
{
  if (values.empty()) {return 0;}
  std::sort(values.begin(), values.end());
  const double pos = p * (values.size()-1);
  const auto low = static_cast<size_t>(pos);
  return values[low] + (values[static_cast<size_t>(std::ceil(pos))]-values[low]) * (pos-low);
}
void sample(std::deque<double> & values, double value)
{
  if (values.size() == 256) {values.pop_front();}
  values.push_back(value);
}
template<typename T>
bool listeners(const std::shared_ptr<rclcpp::Publisher<T>> & pub)
{
  return pub && (pub->get_subscription_count() || pub->get_intra_process_subscription_count());
}

struct Metrics
{
  std::mutex mutex;
  std::map<std::string, uint64_t> counters;
  struct Stage
  {
    uint64_t calls = 0, bytes = 0, previous_calls = 0, previous_bytes = 0;
    std::deque<double> ms;
  };
  std::map<std::string, Stage> stages;
  std::map<std::string, std::deque<double>> ages;
  Ns last = steady_ns();
  void increment(const std::string & name, uint64_t n = 1)
  {
    std::lock_guard<std::mutex> guard(mutex);
    counters[name] += n;
  }
  void stage(const std::string & name, Ns since, size_t bytes = 0, double age = -1)
  {
    const auto now = steady_ns();
    std::lock_guard<std::mutex> guard(mutex);
    auto & stats = stages[name];
    ++stats.calls;
    stats.bytes += bytes;
    sample(stats.ms, (now-since)/1e6);
    if (age >= 0) {sample(ages[name], age);}
  }
  std::vector<Status> report(const std::string & camera, Values health, uint8_t level)
  {
    std::lock_guard<std::mutex> guard(mutex);
    const auto now = steady_ns();
    const double seconds = std::max(0.001, (now-last)/1e9);
    last = now;
    for (const auto & counter : counters) {health[counter.first] = std::to_string(counter.second);}
    auto status = describe(camera, health, level != Status::OK);
    status.level = level;
    status.message = health.at("state");
    std::vector<Status> results{std::move(status)};
    for (auto & stage : stages) {
      auto & t = stage.second;
      const auto window = t.calls-t.previous_calls;
      Values values{{"samples_total", std::to_string(t.calls)}, {"window_samples", std::to_string(window)},
        {"fps", std::to_string(window/seconds)},
        {"payload_MB_s", std::to_string((t.bytes-t.previous_bytes)/seconds/1e6)}};
      if (!t.ms.empty()) {
        values["duration_p50_ms"] = std::to_string(percentile(t.ms, 0.5));
        values["duration_p95_ms"] = std::to_string(percentile(t.ms, 0.95));
        values["duration_max_ms"] = std::to_string(*std::max_element(t.ms.begin(), t.ms.end()));
        t.ms.clear();
      }
      auto age = ages.find(stage.first);
      if (age != ages.end() && !age->second.empty()) {
        values["capture_to_publish_p50_ms"] = std::to_string(percentile(age->second, 0.5));
        values["capture_to_publish_p95_ms"] = std::to_string(percentile(age->second, 0.95));
        values["capture_to_publish_max_ms"] = std::to_string(*std::max_element(age->second.begin(), age->second.end()));
        age->second.clear();
      }
      results.push_back(describe(camera+"/"+stage.first, values));
      t.previous_calls = t.calls;
      t.previous_bytes = t.bytes;
    }
    return results;
  }
};
}

class Camera : public rclcpp::Node
{
public:
  Camera(bool external, const rclcpp::NodeOptions & options)
  : Node(external ? "external_camera_cpp" : "gripper_camera_cpp", options),
    camera_(external ? "external_camera" : "gripper_camera")
  {
    cfg_.external = external;
    const auto input = setting("source", std::string("physical"));
    if (input != "physical" && input != "synthetic") {throw std::invalid_argument("Invalid source");}
    cfg_.synthetic = input == "synthetic";
    cfg_.rgb = setting("rgb", true);
    cfg_.depth = setting("depth", external);
    cfg_.ir = setting("infrared", false);
    cfg_.fps = setting("fps", 30);
    cfg_.serial = setting("serial", std::string{});
    cfg_.device = setting("gripper_device", std::string{});
    cfg_.gripper_config = setting("gripper_config", std::string{});
    cfg_.calibration = setting("gripper_intrinsics", std::string{});
    cfg_.mounts = setting("physical_mounts", std::string{});
    native_ = setting("native_depth", external);
    aligned_ = setting("aligned_depth", external);
    rectified_ = setting("rectification", true);
    temporal_ = setting("temporal", false);
    alpha_ = setting("temporal_alpha", 0.4);
    const auto delta = setting("temporal_delta_z16", 20);
    const auto cloud_hz = setting("cloud_hz", external ? 5.0 : 0.0);
    stride_ = setting("cloud_stride", 2);
    crop_ = setting("cloud_crop", std::vector<double>{});
    ai_width_ = setting("ai_width", 0);
    ai_height_ = setting("ai_height", 0);
    ai_rectified_ = setting("ai_rectified", false);
    debug_ = setting("debug_images", false);
    compressed_ = setting("compressed", false);
    gripper_raw_ = setting("publish_raw", true);
    native_mjpeg_ = setting("native_mjpeg", true);
    retry_.emplace(setting("retry_initial_ms", 250), setting("retry_max_ms", 5000),
      setting("retry_attempts", 8));
    const auto stable = setting("recovery_stable_ms", 1500);
    const auto health_period = setting("health_period_ms", 1000);
    const auto warn_age = setting("warn_age_ms", 500);
    const auto error_age = setting("error_age_ms", 3000);
    const auto faults = setting("synthetic_faults", std::string{});
    if (stable < 100 || stable > 60000 || health_period < 50 || health_period > 5000 ||
      warn_age < 50 || error_age <= warn_age || error_age > 60000 || (!cfg_.synthetic && !faults.empty()))
    {
      throw std::invalid_argument("Invalid health settings or synthetic faults on a physical source");
    }
    fault_plan_ = FaultPlan(faults);
    stable_ns_ = Ns(stable)*1000000;
    warn_age_ns_ = Ns(warn_age)*1000000;
    error_age_ns_ = Ns(error_age)*1000000;
    quality_ = setting("jpeg_quality", 85);
    demand_ = setting("demand_driven", true);
    const auto queue = setting("qos_depth", 1);
    const auto stale = setting("stale_ms", 180.0);
    const auto startup_ms = setting("startup_discovery_ms", 750);
    const auto source_timeout_ms = setting("source_timeout_ms", 5000);
    if (get_parameter("use_sim_time").as_bool()) {throw std::invalid_argument("Camera input requires wall ROS time");}
    if (cfg_.fps < 1 || cfg_.fps > 120 || queue < 1 || queue > 32 || !std::isfinite(stale) || stale <= 0 ||
      stale > 60000 || !std::isfinite(cloud_hz) || (cloud_hz != 0 && (cloud_hz < 0.01 || cloud_hz > 120)) ||
      stride_ < 1 || stride_ > 4096 || !std::isfinite(alpha_) || alpha_ <= 0 || alpha_ > 1 ||
      delta < 1 || delta > 65535 || ai_width_ < 0 || ai_height_ < 0 || ai_width_ > 4096 || ai_height_ > 4096 ||
      (ai_width_ == 0) != (ai_height_ == 0) || startup_ms < 1 || startup_ms > 5000 ||
      quality_ < 1 || quality_ > 100 || source_timeout_ms < 1000 || source_timeout_ms > 60000)
    {
      throw std::invalid_argument("Invalid camera rate, queue, filter or resolution");
    }
    if (!crop_.empty() && (crop_.size() != 6 ||
      !std::all_of(crop_.begin(), crop_.end(), [](double v) {return std::isfinite(v);}) ||
      crop_[0] > crop_[1] || crop_[2] > crop_[3] || crop_[4] > crop_[5]))
    {
      throw std::invalid_argument("cloud_crop requires ordered RGB optical xmin,xmax,ymin,ymax,zmin,zmax");
    }
    if (external && ((!cfg_.rgb && !cfg_.depth) || (cfg_.ir && !cfg_.depth))) {
      throw std::invalid_argument("Select RGB or depth; IR requires depth acquisition");
    }
    if (!external && ai_rectified_ && cfg_.calibration.empty()) {
      throw std::invalid_argument("Rectified AI input requires an exported calibration");
    }
    stale_ns_ = std::llround(stale*1e6);
    source_timeout_ns_ = Ns(source_timeout_ms)*1000000;
    period_ = external && cfg_.rgb && cfg_.depth && cloud_hz > 0 ? std::llround(1e9/cloud_hz) : 0;
    delta_ = delta;
    const auto qos = rclcpp::SensorDataQoS().keep_last(queue);
    if (cfg_.rgb || !external) {declare_stream(color, qos, external || gripper_raw_);}
    if (external && cfg_.depth && native_) {declare_stream(depth, qos);}
    if (external && cfg_.depth && cfg_.rgb && aligned_) {declare_stream(aligned, qos);}
    if (external && cfg_.ir) {declare_stream(left_ir, qos); declare_stream(right_ir, qos);}
    if (!external && rectified_ && !cfg_.calibration.empty()) {declare_stream(rectified, qos);}
    if ((!external || cfg_.rgb) && ai_width_) {declare_stream(ai, qos);}
    if ((!external || cfg_.rgb) && debug_) {debug_pub_ = create_publisher<Image>(camera_+"/debug/image_raw", qos);}
    if ((!external || cfg_.rgb) && compressed_) {
      compressed_pub_ = create_publisher<Compressed>(camera_+"/color/image_raw/compressed", qos);
      guard_topics_.push_back(compressed_pub_->get_topic_name());
    }
    if (period_) {
      cloud_pub_ = create_publisher<Cloud>(camera_+"/points", qos);
      cloud_timing_ = create_publisher<Diagnostic>(camera_+"/points/timing", qos);
      guard_topics_.push_back(cloud_pub_->get_topic_name());
    }
    diagnostics_ = create_publisher<Diagnostic>("camera_diagnostics", qos);
    tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(
      *this, tf2_ros::StaticBroadcasterQoS().transient_local(),
      [](){rclcpp::PublisherOptions o; o.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable; return o;}());
    // Each camera timer has its own node callback group. Frame processing never runs on the executor.
    startup_ = create_wall_timer(std::chrono::milliseconds(startup_ms), [this] {start();});
    timer_ = create_wall_timer(std::chrono::milliseconds(health_period), [this] {report();});
  }

  ~Camera() override
  {
    stop_.store(true);
    end_session();
    if (acquisition_.joinable()) {acquisition_.join();}
  }

private:
  template <typename T>
  T setting(const std::string & name, const T & initial)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, initial, descriptor);
  }
  struct Stream
  {
    rclcpp::Publisher<Image>::SharedPtr image;
    rclcpp::Publisher<Info>::SharedPtr info;
    rclcpp::Publisher<Diagnostic>::SharedPtr timing;
  };
  void declare_stream(Channel channel, const rclcpp::QoS & qos, bool advertise_image = true)
  {
    const auto topic = camera_+"/"+channels[channel];
    auto & s = streams_[channel];
    if (advertise_image) {
      s.image = create_publisher<Image>(topic+"/"+image_names[channel], qos);
      guard_topics_.push_back(s.image->get_topic_name());
    }
    s.info = create_publisher<Info>(topic+"/camera_info", qos);
    s.timing = create_publisher<Diagnostic>(topic+"/timing", qos);
  }
  bool wanted(Channel c) const
  {
    const auto & s = streams_[c];
    return s.image && (!demand_ || listeners(s.image) || listeners(s.info) || listeners(s.timing));
  }
  bool conflict() const
  {
    return std::any_of(guard_topics_.begin(), guard_topics_.end(),
      [this](const auto & topic) {return count_publishers(topic) > 1;});
  }
  enum class State {initializing, streaming, degraded, disconnected, recovering, error};
  static const char * state_name(State state)
  {
    constexpr const char * names[] = {"INITIALIZING", "STREAMING", "DEGRADED", "DISCONNECTED", "RECOVERING", "ERROR"};
    return names[static_cast<size_t>(state)];
  }
  void set_state(State state, const std::string & reason = {})
  {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    state_ = state;
    fault_ = reason;
  }
  void end_session()
  {
    {
      std::lock_guard<std::mutex> lock(slot_mutex_);
      session_stop_.store(true);
    }
    ready_.notify_all();
  }
  void start()
  {
    startup_->cancel();
    if (conflict()) {fail("Another source publishes an active camera topic"); return;}
    fault_epoch_ = steady_ns();
    acquisition_ = std::thread([this] {supervise();});
  }
  void fail(const std::string & message)
  {
    stop_.store(true);
    set_state(State::error, message);
    RCLCPP_ERROR(get_logger(), "%s", message.c_str());
    end_session();
  }
  bool active()
  {
    return !stop_.load() && rclcpp::ok(get_node_base_interface()->get_context());
  }
  bool injected(std::string_view fault) const
  {
    return !fault_plan_.empty() && fault_plan_.has(fault, steady_ns()-fault_epoch_);
  }
  void mark_valid(const Time & time)
  {
    if (!active() || session_stop_.load()) {return;}
    const auto at = steady_ns();
    session_valid_.store(at);
    last_valid_ros_.store(time.ros);
    last_valid_capture_.store(time.capture);
    if (!confirmed_.exchange(true)) {
      confirmed_at_.store(at);
      if (recovering_session_) {metrics_.increment("successful_reconnections");}
      set_state(State::streaming);
    }
  }
  bool fresh(const Time & time)
  {
    if (!active() || session_stop_.load()) {return false;}
    if (steady_ns() - time.capture <= stale_ns_) {return true;}
    metrics_.increment("stale_publications");
    return false;
  }
  void report()
  {
    if (!stop_.load() && conflict()) {fail("Another source publishes an active camera topic");}
    State state;
    std::string fault;
    {std::lock_guard<std::mutex> lock(fault_mutex_); state = state_; fault = fault_;}
    const auto last = last_valid_capture_.load();
    const auto age = last ? std::max<Ns>(0, steady_ns()-last) : 0;
    const auto level = state == State::error || state == State::disconnected || (last && age >= error_age_ns_) ?
      Status::ERROR : state != State::streaming || (last && age >= warn_age_ns_) ? Status::WARN : Status::OK;
    if (state == State::streaming && level != Status::OK) {state = State::degraded;}
    Values health{{"state", state_name(state)}, {"fault", fault}, {"source", cfg_.synthetic ? "synthetic" : "physical"},
      {"last_valid_stamp_ns", std::to_string(last_valid_ros_.load())},
      {"last_valid_frame_age_ms", last ? std::to_string(age/1e6) : "unavailable"},
      {"calibration", calibration_.load() ? "available" : "unavailable"},
      {"timestamp_valid", timestamp_valid_.load() ? "true" : "false"}, {"queue_capacity", "1"}};
    {std::lock_guard<std::mutex> lock(slot_mutex_); health["queue_size"] = slot_ ? "1" : "0";}
    Diagnostic result;
    result.header.stamp = now();
    result.status = metrics_.report(camera_, std::move(health), level);
    struct rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    const double cpu = usage.ru_utime.tv_sec + usage.ru_stime.tv_sec +
      (usage.ru_utime.tv_usec + usage.ru_stime.tv_usec)/1e6;
    const auto steady = steady_ns();
    if (process_at_) {
      result.status.push_back(describe("process", {{"pid", std::to_string(getpid())},
        {"cpu_percent_one_core", std::to_string((cpu-process_cpu_)*1e11/(steady-process_at_))},
        {"peak_rss_mib", std::to_string(usage.ru_maxrss/1024.0)}}));
    }
    process_cpu_ = cpu;
    process_at_ = steady;
    diagnostics_->publish(result);
  }
  void supervise()
  {
    std::string reason;
    bool retrying = false;
    while (active()) {
      bool disconnected = false;
      set_state(retrying ? State::recovering : State::initializing);
      try {
        if (injected("init")) {throw std::runtime_error("Injected initialization failure");}
        auto source = open_source(cfg_);
        recovering_session_ = retrying;
        run_session(*source);
        if (!active()) {break;}
        {std::lock_guard<std::mutex> lock(fault_mutex_); reason = fault_;}
        disconnected = disconnected_;
      } catch (const DeviceDisconnected & e) {
        disconnected = true;
        reason = e.what();
        metrics_.increment("initialization_errors");
      } catch (const std::invalid_argument & e) {
        if (active()) {fail(e.what());}
        break;
      } catch (const std::exception & e) {
        reason = e.what();
        metrics_.increment("initialization_errors");
      }
      if (!active()) {break;}
      const auto delay = retry_->retry();
      if (!delay) {fail("Recovery attempts exhausted: "+reason); break;}
      set_state(disconnected ? State::disconnected : State::degraded, reason);
      RCLCPP_WARN(get_logger(), "%s. Retrying in %ld ms", reason.c_str(), static_cast<long>(delay->count()));
      std::unique_lock<std::mutex> lock(slot_mutex_);
      ready_.wait_for(lock, *delay, [this] {return !active();});
      if (active()) {metrics_.increment("recovery_attempts");}
      retrying = true;
    }
  }
  void run_session(Source & source)
  {
    description_ = source.description;
    calibration_.store(description_.info[color].k[0] > 0 || description_.info[depth].k[0] > 0);
    for (auto & t : description_.transforms) {t.header.stamp = now();}
    tf_->sendTransform(description_.transforms);
    session_valid_.store(0);
    timestamp_valid_.store(false);
    confirmed_.store(false);
    confirmed_at_.store(0);
    session_stop_.store(false);
    disconnected_ = false;
    cloud_due_ = 0;
    sdk_align_.reset();
    temporal_filter_ = TemporalDepth();
    temporal_active_ = false;
    processing_ = std::thread([this] {
      try {process();} catch (const std::exception & e) {
        if (active()) {
          metrics_.increment("processing_errors");
          set_state(State::degraded, e.what());
          end_session();
        }
      }
    });
    try {capture_frames(source);} catch (const DeviceDisconnected & e) {
      if (active()) {
        disconnected_ = true;
        set_state(State::disconnected, e.what());
        metrics_.increment("acquisition_errors");
      }
    } catch (const std::exception & e) {
      if (active()) {
        set_state(State::degraded, e.what());
        metrics_.increment("acquisition_errors");
      }
    }
    end_session();
    processing_.join();
    {std::lock_guard<std::mutex> lock(slot_mutex_); slot_.reset();}
    sdk_align_.reset();
    calibration_.store(false);
  }
  void capture_frames(Source & source)
  {
    std::array<std::optional<uint64_t>, count> previous;
    const auto started = steady_ns();
    while (active() && !session_stop_.load()) {
      const auto began = steady_ns();
      if (began - std::max(started, session_valid_.load()) >= source_timeout_ns_) {
        metrics_.increment("acquisition_timeouts");
        throw std::runtime_error("No valid camera frame before timeout");
      }
      const auto confirmation = confirmed_at_.load();
      if (confirmation && began-confirmation >= stable_ns_ &&
        began-session_valid_.load() < warn_age_ns_)
      {
        retry_->reset();
      }
      if (injected("disconnect")) {throw DeviceDisconnected("Injected device disconnect");}
      if (injected("exception")) {throw std::runtime_error("Injected acquisition exception");}
      if (injected("timeout")) {std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue;}
      auto packet = source.read();
      if (!packet) {continue;}
      if (injected("invalid")) {
        if (cfg_.external) {metrics_.increment("invalid_frames"); continue;}
        packet->fixture_jpeg.reset();
        packet->jpeg = {0xff, 0xd8, 0xff, 0xe0, 0xff};
      }
      for (auto & stamp : packet->stamp) {
        if (!stamp) {continue;}
        if (injected("timestamp")) {stamp->source = 1;}
      }
      packet->rgb_association = packet->stamp[color];
      bool any = false;
      for (size_t c = 0; c < count; ++c) {
        if (!packet->stamp[c]) {continue;}
        const auto seq = packet->stamp[c]->sequence;
        if (previous[c] && seq == *previous[c]) {packet->stamp[c].reset(); continue;}
        if (previous[c]) {
          const auto missing = static_cast<uint32_t>(seq - *previous[c] - 1);
          if (missing && missing < 0x80000000u) {
            metrics_.increment(std::string(channels[c])+"_sequence_gaps", missing);
          }
        }
        any = true;
        previous[c] = seq;
        metrics_.stage(std::string("source_")+channels[c], began);
      }
      if (!any) {continue;}
      if (!cfg_.external && packet->jpeg_bytes().empty()) {metrics_.increment("error_buffers"); continue;}
      if (packet->staging_bytes) {metrics_.increment("compressed_staging_bytes", packet->staging_bytes);}
      {
        std::lock_guard<std::mutex> lock(slot_mutex_);
        if (slot_) {metrics_.increment("queue_replaced");}
        slot_ = std::move(packet);
      }
      ready_.notify_one();
    }
  }
  void publish_timing(rclcpp::Publisher<Diagnostic> & pub, const std_msgs::msg::Header & hdr,
                      const std::string & name, const Time & time, const std::optional<Stamp> & association = {})
  {
    Values details{{"source_timestamp_ns", std::to_string(time.stamp.source)},
      {"source_frame_number", std::to_string(time.stamp.sequence)}, {"source_domain", time.stamp.domain},
      {"conversion", time.conversion}, {"age_ms", std::to_string((steady_ns()-time.capture)/1e6)}};
    if (association) {
      details["rgb_source_ns"] = std::to_string(association->source);
      details["rgb_source_domain"] = association->domain;
      details["rgb_source_frame"] = std::to_string(association->sequence);
    }
    Diagnostic message;
    message.header = hdr;
    message.status.push_back(describe(name, details));
    pub.publish(message);
  }
  void publish_image(Channel channel, Image::UniquePtr image, Info info, const Time & time,
                     const std::optional<Stamp> & association = {})
  {
    auto & s = streams_[channel];
    if (!fresh(time)) {return;}
    const auto began = steady_ns();
    info.header.stamp = rclcpp::Time(time.ros);
    const auto bytes = image ? image->data.size() : 0;
    if (s.image && image) {
      image->header = info.header;
      const auto publish_at = steady_ns();
      s.image->publish(std::move(image));
      metrics_.stage(std::string("image_publish_")+channels[channel], publish_at);
      metrics_.stage(channels[channel], began, bytes, (steady_ns()-time.capture)/1e6);
    }
    s.info->publish(info);
    publish_timing(*s.timing, info.header, camera_+"/"+channels[channel], time, association);
  }
  void publish_rgb_extras(const cv::Mat & rgb, const Info & info, const Time & time,
                          const cv::Mat & ai_input, const Info & ai_info)
  {
    if (wanted(ai)) {
      const auto began = steady_ns();
      auto image = make_image(ai_width_, ai_height_, 3, "rgb8");
      cv::resize(ai_input, view(*image, CV_8UC3), {ai_width_, ai_height_}, 0, 0,
        ai_width_ <= ai_input.cols && ai_height_ <= ai_input.rows ? cv::INTER_AREA : cv::INTER_LINEAR);
      metrics_.stage("resize", began);
      publish_image(ai, std::move(image), resized(ai_info, ai_width_, ai_height_), time);
    }
    if (debug_pub_ && (!demand_ || listeners(debug_pub_)) && fresh(time)) {
      auto image = copy_image(rgb, "rgb8");
      image->header = info.header;
      image->header.stamp = rclcpp::Time(time.ros);
      metrics_.increment("explicit_image_copy_bytes", image->data.size());
      debug_pub_->publish(std::move(image));
    }
    if ((cfg_.external || !native_mjpeg_) && requested_compressed() && fresh(time)) {
      const auto began = steady_ns();
      cv::cvtColor(rgb, encode_bgr_, cv::COLOR_RGB2BGR);
      auto image = std::make_unique<Compressed>();
      image->header = info.header;
      image->header.stamp = rclcpp::Time(time.ros);
      image->format = "rgb8; jpeg compressed bgr8";
      cv::imencode(".jpg", encode_bgr_, image->data, {cv::IMWRITE_JPEG_QUALITY, quality_});
      metrics_.stage("jpeg_encode", began, image->data.size());
      compressed_pub_->publish(std::move(image));
    }
  }

  bool requested_compressed() const
  {
    return compressed_pub_ && (!demand_ || listeners(compressed_pub_));
  }
  void publish_native_jpeg(Packet & packet, const Time & time)
  {
    if (!fresh(time)) {return;}
    const auto began = steady_ns();
    auto image = std::make_unique<Compressed>();
    image->header = description_.info[color].header;
    image->header.stamp = rclcpp::Time(time.ros);
    image->format = "rgb8; jpeg compressed bgr8";
    if (packet.fixture_jpeg) {
      image->data = *packet.fixture_jpeg;
      metrics_.increment("fixture_jpeg_copy_bytes", image->data.size());
    } else {
      image->data = std::move(packet.jpeg);
    }
    const auto bytes = image->data.size();
    compressed_pub_->publish(std::move(image));
    metrics_.stage("native_mjpeg", began, bytes, (steady_ns()-time.capture)/1e6);
  }

  void process()
  {
    std::optional<DepthGeometry> geometry;
    if (cfg_.external && cfg_.depth) {
      geometry.emplace(description_.info[cfg_.rgb ? color : depth], description_.native_z_row,
        description_.native_tz, description_.scale);
    }
    std::optional<Rectifier> maps;
    if (!cfg_.external && !cfg_.calibration.empty() && (streams_[rectified].image || ai_rectified_)) {
      maps = rectifier(description_.info[color], description_.preserve, description_.crop);
      maps->info.header.frame_id = description_.info[color].header.frame_id;
    }
    std::array<Clock, count> clocks;
    std::array<std::optional<Ns>, count> previous_source;
    while (active() && !session_stop_.load()) {
      std::optional<Packet> packet;
      {
        std::unique_lock<std::mutex> lock(slot_mutex_);
        ready_.wait(lock, [this] {return !active() || session_stop_.load() || slot_.has_value();});
        if (!active() || session_stop_.load()) {break;}
        packet.swap(slot_);
      }
      const auto began = steady_ns();
      std::array<std::optional<Time>, count> stamps;
      if (injected("processing_delay")) {std::this_thread::sleep_for(std::chrono::milliseconds(90));}
      const auto ros_now = now().nanoseconds();
      for (size_t c = 0; c < count; ++c) {
        if (!packet->stamp[c]) {continue;}
        const auto & stamp = *packet->stamp[c];
        auto & previous = previous_source[c];
        const bool timestamp_known = stamp.domain != "v4l2_unknown" && stamp.domain != "unknown";
        if (!timestamp_known || !previous || stamp.source > *previous) {
          if (timestamp_known) {previous = stamp.source;}
          stamps[c] = clocks[c].convert(stamp, ros_now - (steady_ns() - stamp.arrival));
        }
        if (stamps[c] && injected("stale")) {stamps[c]->capture -= 2*stale_ns_;}
        if (c == size_t(cfg_.external && cfg_.depth ? depth : color)) {
          timestamp_valid_.store(stamps[c] && stamps[c]->ros > last_ros_[c]);
        }
        if (!stamps[c] || stamps[c]->ros <= last_ros_[c]) {
          metrics_.increment(std::string(channels[c])+"_invalid_timestamp");
          stamps[c].reset();
        } else if (steady_ns()-stamps[c]->capture > stale_ns_) {
          metrics_.increment("stale_frames");
          stamps[c].reset();
        } else {
          last_ros_[c] = stamps[c]->ros;
        }
      }
      if (cfg_.external) {
        const auto & primary = stamps[cfg_.depth ? depth : color];
        if (primary) {mark_valid(*primary);}
        process_depth(*packet, stamps, geometry);
      } else if (stamps[color]) {
        process_jpeg(*packet, *stamps[color], maps);
      }
      metrics_.stage("processing", began);
    }
  }
  void process_jpeg(Packet & packet, const Time & time, const std::optional<Rectifier> & maps)
  {
    const auto & jpeg = packet.jpeg_bytes();
    const auto & info = description_.info[color];
    if (!jpeg_has_geometry(jpeg, info.width, info.height)) {
      metrics_.increment("invalid_frames");
      return;
    }
    const bool raw_wanted = streams_[color].image && (!demand_ || listeners(streams_[color].image));
    const bool rect_requested = wanted(rectified);
    const bool compressed_wanted = requested_compressed();
    const bool decode = raw_wanted || rect_requested || wanted(ai) ||
      (debug_pub_ && (!demand_ || listeners(debug_pub_))) || (compressed_wanted && !native_mjpeg_);
    if (!decode) {
      mark_valid(time);
      if (compressed_wanted) {publish_native_jpeg(packet, time);}
      publish_image(color, {}, info, time);
      return;
    }
    const auto began = steady_ns();
    try {
      if (cv::imdecode(jpeg, cv::IMREAD_COLOR, &decode_bgr_).empty() ||
        decode_bgr_.cols != static_cast<int>(description_.info[color].width) ||
        decode_bgr_.rows != static_cast<int>(description_.info[color].height))
      {
        metrics_.increment("decode_failures");
        return;
      }
    } catch (const cv::Exception &) {
      metrics_.increment("decode_failures");
      return;
    }
    mark_valid(time);
    metrics_.stage("jpeg_decode", began);
    const auto allocation_at = steady_ns();
    Image::UniquePtr raw;
    cv::Mat rgb;
    if (raw_wanted) {
      raw = make_image(decode_bgr_.cols, decode_bgr_.rows, 3, "rgb8");
      rgb = view(*raw, CV_8UC3);
      metrics_.stage("allocate_rgb_message", allocation_at, raw->data.size());
    } else {
      rgb = rgb_scratch_;
    }
    const auto color_at = steady_ns();
    cv::cvtColor(decode_bgr_, rgb, cv::COLOR_BGR2RGB);
    if (!raw) {rgb_scratch_ = rgb;}
    metrics_.stage("color_convert", color_at);
    Image::UniquePtr corrected;
    cv::Mat rect;
    if (maps && (rect_requested || (ai_rectified_ && wanted(ai)))) {
      const auto at = steady_ns();
      corrected = make_image(maps->info.width, maps->info.height, 3, "rgb8");
      rect = view(*corrected, CV_8UC3);
      cv::remap(rgb, rect, maps->first, maps->second, cv::INTER_LINEAR);
      metrics_.stage("rectify", at);
    }
    const bool corrected_ai = ai_rectified_ && !rect.empty();
    publish_rgb_extras(rgb, description_.info[color], time, corrected_ai ? rect : rgb,
      corrected_ai ? maps->info : description_.info[color]);
    if (compressed_wanted && native_mjpeg_) {publish_native_jpeg(packet, time);}
    publish_image(color, std::move(raw), info, time);
    if (rect_requested && corrected) {
      publish_image(rectified, std::move(corrected), maps->info, time);
    }
  }

  void process_depth(const Packet & packet, const std::array<std::optional<Time>, count> & stamps,
                     const std::optional<DepthGeometry> & geometry)
  {
    for (const auto c : {color, left_ir, right_ir}) {
      if (!stamps[c]) {continue;}
      if (c == color) {
        publish_rgb_extras(packet.image[c], description_.info[c], *stamps[c], packet.image[c], description_.info[c]);
      }
      const auto at = steady_ns();
      auto image = copy_image(packet.image[c], c == color ? "rgb8" : "mono8");
      metrics_.stage(std::string("pack_")+channels[c], at);
      metrics_.increment("explicit_image_copy_bytes", image->data.size());
      publish_image(c, std::move(image), description_.info[c], *stamps[c]);
    }
    if (!stamps[depth] || !geometry) {return;}
    const auto & t = *stamps[depth];
    if (streams_[depth].image) {
      const auto at = steady_ns();
      auto metric = geometry->metric(packet.image[depth], false);
      metrics_.stage("native_metric", at);
      publish_image(depth, std::move(metric), description_.info[depth], t);
    }
    const bool align_wanted = wanted(aligned);
    const bool cloud_requested = cloud_pub_ && (!demand_ || listeners(cloud_pub_));
    if (!align_wanted && !cloud_requested && temporal_active_) {
      temporal_filter_ = TemporalDepth();
      temporal_active_ = false;
    }
    const bool cloud_wanted = cloud_requested && t.ros >= cloud_due_;
    if ((!align_wanted && !cloud_wanted) || packet.image[color].empty()) {return;}
    const auto at = steady_ns();
    cv::Mat raw;
    rs2::frameset registered;
    if (cfg_.synthetic) {
      // The synthetic source provides a pre-registered identity raster.
      raw = packet.image[depth];
    } else {
      if (!sdk_align_) {sdk_align_.emplace(RS2_STREAM_COLOR);}
      registered = sdk_align_->process(packet.lease);
      auto frame = registered.get_depth_frame();
      if (!frame) {metrics_.increment("missing_alignment"); return;}
      raw = sdk_image(frame, CV_16U);
    }
    metrics_.stage("registration", at);
    if (temporal_) {
      const auto start = steady_ns();
      raw = temporal_filter_.update(raw, alpha_, delta_);
      temporal_active_ = true;
      metrics_.stage("temporal_filter", start);
    }
    const auto metric_at = steady_ns();
    auto metric = geometry->metric(raw, true);
    metrics_.stage("aligned_metric", metric_at);
    if (cloud_wanted) {
      const auto cloud_at = steady_ns();
      if (!cloud_due_) {cloud_due_ = t.ros;}
      cloud_due_ += ((t.ros-cloud_due_)/period_+1)*period_;
      auto cloud = geometry->cloud(*metric, packet.image[color], stride_, crop_);
      if (!fresh(t)) {return;}
      cloud->header = description_.info[color].header;
      cloud->header.stamp = rclcpp::Time(t.ros);
      auto hdr = cloud->header;
      const auto bytes = cloud->data.size();
      metrics_.stage("cloud_generate", cloud_at);
      const auto publish_at = steady_ns();
      cloud_pub_->publish(std::move(cloud));
      publish_timing(*cloud_timing_, hdr, camera_+"/points", t, packet.rgb_association);
      metrics_.stage("points", publish_at, bytes, (steady_ns()-t.capture)/1e6);
    }
    if (align_wanted) {
      publish_image(aligned, std::move(metric), description_.info[aligned], t, packet.rgb_association);
    }
  }

  Config cfg_;
  std::string camera_;
  bool native_, aligned_, rectified_, temporal_, ai_rectified_, debug_, compressed_, demand_, temporal_active_ = false;
  int stride_, ai_width_, ai_height_, quality_, delta_;
  bool gripper_raw_, native_mjpeg_, recovering_session_ = false, disconnected_ = false;
  Ns stable_ns_, warn_age_ns_, error_age_ns_, fault_epoch_ = 0;
  FaultPlan fault_plan_;
  std::optional<Backoff> retry_;
  std::array<Ns, count> last_ros_{};
  std::atomic<Ns> session_valid_{0}, confirmed_at_{0}, last_valid_ros_{0}, last_valid_capture_{0};
  std::atomic<bool> session_stop_{false}, calibration_{false}, confirmed_{false}, timestamp_valid_{false};
  State state_ = State::initializing;
  double alpha_, process_cpu_ = 0;
  Ns stale_ns_, source_timeout_ns_, period_, cloud_due_ = 0, process_at_ = 0;
  Description description_;
  Metrics metrics_;
  std::vector<std::string> guard_topics_;
  std::vector<double> crop_;
  std::array<Stream, count> streams_;
  rclcpp::Publisher<Image>::SharedPtr debug_pub_;
  rclcpp::Publisher<Compressed>::SharedPtr compressed_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  rclcpp::Publisher<Diagnostic>::SharedPtr diagnostics_, cloud_timing_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr startup_, timer_;
  std::atomic<bool> stop_{false};
  std::thread acquisition_, processing_;
  std::mutex slot_mutex_, fault_mutex_;
  std::string fault_;
  std::condition_variable ready_;
  std::optional<Packet> slot_;
  std::optional<rs2::align> sdk_align_;
  TemporalDepth temporal_filter_;
  cv::Mat decode_bgr_, encode_bgr_, rgb_scratch_;
};

class ExternalCamera : public Camera
{
public:
  explicit ExternalCamera(const rclcpp::NodeOptions & options) : Camera(true, options) {}
};
class GripperCamera : public Camera
{
public:
  explicit GripperCamera(const rclcpp::NodeOptions & options) : Camera(false, options) {}
};

class CameraSync : public rclcpp::Node
{
public:
  explicit CameraSync(const rclcpp::NodeOptions & options) : Node("camera_sync_cpp", options)
  {
    const auto slop = declare_parameter("sync_slop_ms", 40.0);
    if (!(slop > 0 && slop <= 500)) {throw std::invalid_argument("Invalid synchronization tolerance");}
    slop_ = slop;
    pairs_.emplace(std::llround(slop*1e6));
    const auto qos = rclcpp::SensorDataQoS().keep_last(8);
    sync_ = create_publisher<Diagnostic>("camera_sync", qos);
    diagnostics_ = create_publisher<Diagnostic>("camera_diagnostics", qos);
    expected_ = declare_parameter("cameras", std::vector<std::string>{"external_camera", "gripper_camera"});
    const bool pair_rgb = declare_parameter("pair_rgb", true);
    const auto health_timeout_ms = declare_parameter("health_timeout_ms", 3000);
    if (health_timeout_ms < 200 || health_timeout_ms > 60000) {
      throw std::invalid_argument("Invalid health timeout");
    }
    health_timeout_ns_ = Ns(health_timeout_ms)*1000000;
    health_ = create_publisher<Diagnostic>("perception_health", qos);
    health_sub_ = create_subscription<Diagnostic>("camera_diagnostics", qos, [this](Diagnostic::ConstSharedPtr message) {
      for (const auto & status : message->status) {
        if (std::find(expected_.begin(), expected_.end(), status.name) != expected_.end()) {
          camera_health_[status.name] = {steady_ns(), status};
        }
      }
    });
    for (size_t i = 0; pair_rgb && i < 2; ++i) {
      const auto topic = i == 0 ? "external_camera/color/timing" : "gripper_camera/color/timing";
      sources_[i] = create_subscription<Diagnostic>(topic, qos, [this, i](Diagnostic::ConstSharedPtr msg) {
        auto matched = pairs_->push(i, ns(msg->header.stamp));
        if (!matched) {return;}
        const double delta = (matched->second - matched->first)/1e6;
        sample(offsets_, delta);
        Diagnostic pair;
        pair.header.stamp = msg->header.stamp;
        pair.status.push_back(describe("approximate_color_pair",
          {{"external_stamp_ns", std::to_string(matched->first)}, {"gripper_stamp_ns", std::to_string(matched->second)},
          {"gripper_minus_external_ms", std::to_string(delta)}, {"sync_slop_ms", std::to_string(slop_)}}));
        sync_->publish(pair);
      });
    }
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      Diagnostic health;
      health.header.stamp = now();
      uint8_t level = Status::OK;
      int healthy = 0;
      for (const auto & camera : expected_) {
        const auto row = camera_health_.find(camera);
        if (row == camera_health_.end() || steady_ns()-row->second.first > health_timeout_ns_) {
          auto missing = describe(camera, {{"state","UNAVAILABLE"}}, true);
          missing.level = Status::STALE;
          health.status.push_back(std::move(missing));
        } else {
          health.status.push_back(row->second.second);
        }
        level = std::max(level, health.status.back().level);
        healthy += health.status.back().level == Status::OK;
      }
      auto summary = describe("perception", {{"healthy_cameras", std::to_string(healthy)},
        {"configured_cameras", std::to_string(expected_.size())}}, level != Status::OK);
      summary.level = level;
      health.status.push_back(std::move(summary));
      health_->publish(health);
      auto absolute = offsets_;
      for (auto & d : absolute) {d = std::abs(d);}
      Diagnostic diag;
      diag.header.stamp = now();
      Values fields{{"pairs_in_window", std::to_string(offsets_.size())},
        {"unpaired_external", std::to_string(pairs_->unmatched[0])}, {"unpaired_gripper", std::to_string(pairs_->unmatched[1])}};
      if (!offsets_.empty()) {
        fields["signed_median_ms"] = std::to_string(percentile(offsets_, 0.5));
        fields["absolute_p95_ms"] = std::to_string(percentile(absolute, 0.95));
      }
      diag.status.push_back(describe("approximate_color_sync", fields));
      diagnostics_->publish(diag);
      offsets_.clear();
    });
  }
private:
  Ns health_timeout_ns_;
  std::vector<std::string> expected_;
  std::map<std::string, std::pair<Ns, Status>> camera_health_;
  rclcpp::Publisher<Diagnostic>::SharedPtr health_;
  rclcpp::Subscription<Diagnostic>::SharedPtr health_sub_;
  double slop_;
  std::optional<Pairs> pairs_;
  std::deque<double> offsets_;
  std::array<rclcpp::Subscription<Diagnostic>::SharedPtr, 2> sources_;
  rclcpp::Publisher<Diagnostic>::SharedPtr sync_, diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class ImageObserver : public rclcpp::Node
{
public:
  explicit ImageObserver(const rclcpp::NodeOptions & options) : Node("perception_observer", options)
  {
    const auto topics = declare_parameter("topics", std::vector<std::string>{
        "external_camera/color/image_raw", "gripper_camera/color/image_raw"});
    const auto queue = declare_parameter("qos_depth", 1);
    const auto delay = declare_parameter("delay_ms", 0);
    const auto serialized = declare_parameter("serialized", false);
    const auto expose_ages = declare_parameter("sample_ages", false);
    if (queue < 1 || queue > 32 || delay < 0 || delay > 500) {
      throw std::invalid_argument("Invalid observer queue or delay");
    }
    delay_ = std::chrono::milliseconds(delay);
    const auto qos = rclcpp::SensorDataQoS().keep_last(queue);
    metrics_pub_ = create_publisher<Diagnostic>("perception_observer/diagnostics", qos);
    for (const auto & topic : topics) {
      if (topic.size() >= 11 && topic.compare(topic.size()-11, 11, "/compressed") == 0) {
        subscribe<Compressed>(topic, qos, serialized);
      } else {
        subscribe<Image>(topic, qos, serialized);
      }
    }
    timer_ = create_wall_timer(std::chrono::seconds(1), [this, expose_ages] {
      const auto tick = steady_ns();
      const auto elapsed = std::max(0.001, (tick-previous_)/1e9);
      Diagnostic msg;
      msg.header.stamp = now();
      for (auto & item : observed_) {
        auto & v = item.second;
        Values values{{"received", std::to_string(v.total)}, {"invalid_frames", std::to_string(v.invalid)},
          {"intra_process_received", std::to_string(v.local)}, {"received_bytes", std::to_string(v.bytes)},
          {"fps", std::to_string((v.total-v.last)/elapsed)},
          {"payload_MB_s", std::to_string((v.bytes-v.last_bytes)/elapsed/1e6)}};
        if (!v.ages.empty()) {
          values["age_p50_ms"] = std::to_string(percentile(v.ages, 0.5));
          values["age_p95_ms"] = std::to_string(percentile(v.ages, 0.95));
          values["age_max_ms"] = std::to_string(*std::max_element(v.ages.begin(),v.ages.end()));
          if (expose_ages) {
            std::string list;
            for (double age : v.ages) {
              if (!list.empty()) {list += ',';}
              list += std::to_string(age);
            }
            values["age_samples_ms"] = std::move(list);
          }
          v.ages.clear();
        }
        msg.status.push_back(describe(item.first, values));
        v.last = v.total;
        v.last_bytes = v.bytes;
      }
      if (!msg.status.empty()) {metrics_pub_->publish(msg);}
      previous_ = tick;
    });
  }
private:
  struct Count
  {
    uint64_t total = 0, local = 0, bytes = 0, last = 0, last_bytes = 0, invalid = 0;
    std::deque<double> ages;
  };
  void count(const std::string & topic, size_t bytes, bool valid,
             const rclcpp::MessageInfo & info, Ns stamp = 0)
  {
    auto & entry = observed_[topic];
    entry.total++;
    entry.invalid += !valid;
    entry.bytes += bytes;
    entry.local += info.get_rmw_message_info().from_intra_process;
    if (stamp) {sample(entry.ages, (wall_ns()-stamp)/1e6);}
    if (delay_.count()) {std::this_thread::sleep_for(delay_);}
  }
  template<typename Message>
  void subscribe(const std::string & topic, const rclcpp::QoS & qos, bool serialized)
  {
    if (serialized) {
      rclcpp::SubscriptionOptions options;
      options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      subscriptions_.push_back(create_subscription<Message>(topic, qos,
        [this, topic](const rclcpp::SerializedMessage & msg, const rclcpp::MessageInfo & info) {
          count(topic, msg.size(), msg.size() > 0, info);
        }, options));
      return;
    }
    subscriptions_.push_back(create_subscription<Message>(topic, qos,
      [this, topic](typename Message::ConstSharedPtr image, const rclcpp::MessageInfo & info) {
        bool valid;
        if constexpr (std::is_same_v<Message, Image>) {
          valid = image->step && image->data.size() == size_t(image->step)*image->height;
        } else {
          valid = image->data.size() >= 2 && image->data[0] == 0xff && image->data[1] == 0xd8;
        }
        count(topic, image->data.size(), valid, info, ns(image->header.stamp));
      }));
  }
  std::map<std::string, Count> observed_;
  Ns previous_ = steady_ns();
  std::chrono::milliseconds delay_{0};
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Publisher<Diagnostic>::SharedPtr metrics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}

RCLCPP_COMPONENTS_REGISTER_NODE(remibot::ExternalCamera)
RCLCPP_COMPONENTS_REGISTER_NODE(remibot::GripperCamera)
RCLCPP_COMPONENTS_REGISTER_NODE(remibot::CameraSync)
RCLCPP_COMPONENTS_REGISTER_NODE(remibot::ImageObserver)
