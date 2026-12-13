#include "sources.hpp"

#include <yaml-cpp/yaml.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <system_error>
#include <thread>

namespace remibot
{
using namespace std::chrono;
Ns steady_ns()
{
  // V4L2 timestamps are CLOCK_MONOTONIC on Linux.
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}
Ns wall_ns() {return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();}

namespace
{
constexpr char external_frame[] = "external_camera_color_optical_frame";
constexpr char native_frame[] = "external_camera_depth_optical_frame";
constexpr char gripper_frame[] = "gripper_camera_optical_frame";
constexpr char left_frame[] = "external_camera_left_ir_optical_frame";
constexpr char right_frame[] = "external_camera_right_ir_optical_frame";

Transform tf(const std::string & parent, const std::string & child, const cv::Vec3d & xyz,
             const cv::Vec4d & q)
{
  Transform out;
  out.header.frame_id = parent;
  out.child_frame_id = child;
  out.transform.translation.x = xyz[0];
  out.transform.translation.y = xyz[1];
  out.transform.translation.z = xyz[2];
  out.transform.rotation.x = q[0];
  out.transform.rotation.y = q[1];
  out.transform.rotation.z = q[2];
  out.transform.rotation.w = q[3];
  return out;
}

void setup_tf(Description & desc, const Config & cfg)
{
  const auto mount = cfg.external ? "external_camera_mount" : "gripper_camera_mount";
  const auto frame = cfg.external ? external_frame : gripper_frame;
  // The external mount convention is defined relative to the RGB profile.
  if (!cfg.external || cfg.rgb) {
    desc.transforms.push_back(tf(mount, frame, {0,0,0}, {-0.5, 0.5, -0.5, 0.5}));
  } else if (!cfg.mounts.empty()) {
    throw std::invalid_argument("Measured external mount requires the calibrated RGB optical chain");
  }
  if (cfg.mounts.empty()) {return;}
  const auto doc = YAML::LoadFile(cfg.mounts);
  if (doc["schema"].as<int>() != 1 || doc["scope"].as<std::string>() != "physical_measured" ||
    doc["provenance"].as<std::string>().empty())
  {
    throw std::invalid_argument("Measured physical mounts require schema 1 and provenance");
  }
  const auto mounts = doc["mounts"];
  if (!mounts.IsMap() || mounts.size() != 2) {throw std::invalid_argument("Expected both measured mounts");}
  for (const auto * camera : {"external_camera", "gripper_camera"}) {
    const auto pose = mounts[camera];
    const bool external = std::string(camera) == "external_camera";
    const std::string parent = external ? "base_link" : "gripper_base";
    const auto rpy = pose["rpy_rad"].as<std::vector<double>>();
    const auto xyz = pose["xyz_m"].as<std::vector<double>>();
    const auto finite_xyz = [](const auto & a) {
      return a.size() == 3 && std::all_of(a.begin(), a.end(), [](double v) {return std::isfinite(v);});
    };
    if (pose["parent"].as<std::string>() != parent || !finite_xyz(rpy) || !finite_xyz(xyz)) {
      throw std::invalid_argument("Invalid measured mount");
    }
    if (external != cfg.external) {continue;}
    const double cr = std::cos(rpy[0]/2), sr = std::sin(rpy[0]/2);
    const double cp = std::cos(rpy[1]/2), sp = std::sin(rpy[1]/2);
    const double cy = std::cos(rpy[2]/2), sy = std::sin(rpy[2]/2);
    desc.transforms.push_back(tf(parent, mount, {xyz[0], xyz[1], xyz[2]},
      {sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy}));
  }
}

Info sdk_info(const rs2::video_stream_profile & profile, const char * frame)
{
  const auto i = profile.get_intrinsics();
  std::vector<double> d(i.coeffs, i.coeffs + 5);
  std::string model = "plumb_bob";
  if (i.model == RS2_DISTORTION_KANNALA_BRANDT4) {
    model = "equidistant";
    d.resize(4);
  } else if (i.model == RS2_DISTORTION_NONE) {
    d.assign(5, 0);
  } else if (i.model != RS2_DISTORTION_BROWN_CONRADY &&
    std::any_of(d.begin(), d.end(), [](double v) {return v != 0;}))
  {
    throw std::runtime_error("SDK profile distortion cannot be expressed as CameraInfo");
  }
  auto out = pinhole(i.width, i.height, {i.fx,0,i.ppx,0,i.fy,i.ppy,0,0,1}, d, model);
  out.header.frame_id = frame;
  return out;
}

Transform sdk_tf(const char * parent, const char * child, const rs2_extrinsics & ex)
{
  // SDK pose transforms parent points into child coordinates. TF stores the inverse.
  cv::Matx33d r(
    ex.rotation[0], ex.rotation[1], ex.rotation[2],
    ex.rotation[3], ex.rotation[4], ex.rotation[5],
    ex.rotation[6], ex.rotation[7], ex.rotation[8]);
  cv::Vec3d rv;
  cv::Rodrigues(r, rv);
  const auto magnitude = cv::norm(rv);
  const auto v = magnitude > 1e-12 ? rv * (std::sin(magnitude/2) / magnitude) : cv::Vec3d(0,0,0);
  const auto t = -r * cv::Vec3d(ex.translation[0], ex.translation[1], ex.translation[2]);
  return tf(parent, child, t, {v[0], v[1], v[2], std::cos(magnitude/2)});
}

class RealSense final : public Source
{
public:
  explicit RealSense(const Config & cfg) : cfg_(cfg)
  {
    rs2::config request;
    if (!cfg.serial.empty()) {request.enable_device(cfg.serial);}
    if (cfg.rgb) {request.enable_stream(RS2_STREAM_COLOR, 0, 640, 480, RS2_FORMAT_RGB8, cfg.fps);}
    if (cfg.depth) {request.enable_stream(RS2_STREAM_DEPTH, 0, 640, 480, RS2_FORMAT_Z16, cfg.fps);}
    if (cfg.ir) {
      for (int index : {1, 2}) {
        request.enable_stream(RS2_STREAM_INFRARED, index, 640, 480, RS2_FORMAT_Y8, cfg.fps);
      }
    }
    setup_tf(description, cfg);
    if (context_.query_devices().size() == 0) {throw DeviceDisconnected("No RealSense device enumerated");}
    const auto active = pipeline_.start(request);
    if (cfg.rgb) {
      const auto profile = active.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
      description.info[color] = sdk_info(profile, external_frame);
      description.info[aligned] = description.info[color];
    }
    if (cfg.depth) {
      const auto profile = active.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
      description.scale = active.get_device().first<rs2::depth_sensor>().get_depth_scale();
      if (!(description.scale > 0) || !std::isfinite(description.scale)) {
        throw std::runtime_error("Invalid RealSense depth scale");
      }
      description.info[depth] = sdk_info(profile, native_frame);
      if (cfg.rgb) {
        const auto ex = active.get_stream(RS2_STREAM_COLOR).get_extrinsics_to(profile);
        description.native_z_row = {ex.rotation[2], ex.rotation[5], ex.rotation[8]};
        description.native_tz = ex.translation[2];
        description.transforms.push_back(sdk_tf(external_frame, native_frame, ex));
      }
      if (cfg.ir) {
        for (auto channel : {left_ir, right_ir}) {
          const auto ir_profile = active.get_stream(RS2_STREAM_INFRARED, channel == left_ir ? 1 : 2);
          const auto frame = channel == left_ir ? left_frame : right_frame;
          description.info[channel] = sdk_info(ir_profile.as<rs2::video_stream_profile>(), frame);
          description.transforms.push_back(sdk_tf(native_frame, frame, profile.get_extrinsics_to(ir_profile)));
        }
      }
    }
  }

  std::optional<Packet> read() override
  {
    Packet packet;
    if (!pipeline_.poll_for_frames(&packet.lease)) {
      std::this_thread::sleep_for(milliseconds(2));
      return std::nullopt;
    }
    const auto arrival = steady_ns(), wall = wall_ns();
    const auto add = [&](Channel channel, const rs2::video_frame & frame, int type) {
        if (!frame) {return;}
        packet.image[channel] = sdk_image(frame, type);
        const auto clock = frame.get_frame_timestamp_domain();
        const auto domain = clock == RS2_TIMESTAMP_DOMAIN_HARDWARE_CLOCK ? "hardware_clock" :
          clock == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME ? "system_time" :
          clock == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME ? "global_time" : "unknown";
        packet.stamp[channel] = Stamp{std::llround(frame.get_timestamp()*1e6), arrival, wall,
          frame.get_frame_number(), domain};
      };
    if (cfg_.rgb) {add(color, packet.lease.get_color_frame(), CV_8UC3);}
    if (cfg_.depth) {add(depth, packet.lease.get_depth_frame(), CV_16U);}
    if (cfg_.ir) {
      add(left_ir, packet.lease.get_infrared_frame(1), CV_8U);
      add(right_ir, packet.lease.get_infrared_frame(2), CV_8U);
    }
    return packet;
  }
private:
  Config cfg_;
  rs2::context context_;
  rs2::pipeline pipeline_{context_};
};

int ioctl_call(int fd, unsigned long request, void * arg)
{
  int result;
  do {result = ioctl(fd, request, arg);} while (result < 0 && errno == EINTR);
  return result;
}
void checked(int fd, unsigned long request, void * arg, const char * label)
{
  if (ioctl_call(fd, request, arg) < 0) {throw std::system_error(errno, std::generic_category(), label);}
}
std::string value(const std::filesystem::path & file)
{
  std::ifstream in(file);
  std::string result;
  in >> result;
  return result;
}
bool matches_usb(const std::string & path, const std::string & id)
{
  namespace fs = std::filesystem;
  std::error_code error;
  auto device = fs::canonical(fs::path("/sys/class/video4linux") / fs::path(path).filename() / "device", error);
  if (error) {return false;}
  while (device != device.root_path() && !device.empty()) {
    const auto vendor = value(device / "idVendor");
    if (!vendor.empty()) {return vendor + ":" + value(device / "idProduct") == id;}
    device = device.parent_path();
  }
  return false;
}
bool capture_capable(int fd)
{
  v4l2_capability cap{};
  if (ioctl_call(fd, VIDIOC_QUERYCAP, &cap) < 0) {return false;}
  const auto flags = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
  return (flags & V4L2_CAP_VIDEO_CAPTURE) && (flags & V4L2_CAP_STREAMING);
}

class Microdia final : public Source
{
public:
  explicit Microdia(const Config & cfg)
  {
    setup_tf(description, cfg);
    const auto doc = YAML::LoadFile(cfg.gripper_config);
    if (doc["schema"].as<int>() != 1) {throw std::invalid_argument("Unsupported camera settings schema");}
    const auto p = doc["profile"];
    const int width = p["width"].as<int>(), height = p["height"].as<int>(), fps = p["fps"].as<int>();
    const auto fourcc = p["fourcc"].as<std::string>();
    if (width <= 0 || height <= 0 || fps <= 0 || fourcc != "MJPG") {
      throw std::invalid_argument("C++ Microdia capture requires a positive MJPG profile");
    }
    setup_gripper_info(description, cfg, width, height, fps);
    try {
      fd_ = open_device(cfg.device, doc["usb_id"].as<std::string>());
      v4l2_format format{};
      format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      format.fmt.pix.width = width;
      format.fmt.pix.height = height;
      format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
      format.fmt.pix.field = V4L2_FIELD_ANY;
      checked(fd_, VIDIOC_S_FMT, &format, "V4L2 set format");
      v4l2_streamparm rate{};
      rate.type = format.type;
      rate.parm.capture.timeperframe = {1, static_cast<uint32_t>(fps)};
      checked(fd_, VIDIOC_S_PARM, &rate, "V4L2 set rate");
      checked(fd_, VIDIOC_G_FMT, &format, "V4L2 read format");
      checked(fd_, VIDIOC_G_PARM, &rate, "V4L2 read rate");
      const auto period = rate.parm.capture.timeperframe;
      if (format.fmt.pix.width != static_cast<unsigned>(width) ||
        format.fmt.pix.height != static_cast<unsigned>(height) ||
        format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG || !period.numerator ||
        std::abs(static_cast<double>(period.denominator)/period.numerator - fps) > 0.15)
      {
        throw std::runtime_error("Microdia profile differs from requested settings");
      }
      v4l2_requestbuffers request{};
      request.type = format.type;
      request.memory = V4L2_MEMORY_MMAP;
      request.count = 4;
      checked(fd_, VIDIOC_REQBUFS, &request, "V4L2 allocate buffers");
      if (request.count < 2) {throw std::runtime_error("Microdia provided too few buffers");}
      buffers_.reserve(request.count);
      for (unsigned i = 0; i < request.count; ++i) {
        auto buffer = descriptor();
        buffer.index = i;
        checked(fd_, VIDIOC_QUERYBUF, &buffer, "V4L2 buffer properties");
        void * ptr = mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buffer.m.offset);
        if (ptr == MAP_FAILED) {throw std::system_error(errno, std::generic_category(), "V4L2 mmap");}
        buffers_.emplace_back(ptr, buffer.length);
        checked(fd_, VIDIOC_QBUF, &buffer, "V4L2 enqueue");
      }
      auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      checked(fd_, VIDIOC_STREAMON, &type, "V4L2 stream start");
      streaming_ = true;
      configure(doc["controls"]);
    } catch (...) {
      close_device();
      throw;
    }
  }
  ~Microdia() override {close_device();}

  static void setup_gripper_info(Description & description, const Config & cfg, int width, int height, int fps)
  {
    auto & info = description.info[color];
    info.width = width;
    info.height = height;
    if (!cfg.calibration.empty()) {
      const auto doc = YAML::LoadFile(cfg.calibration);
      const auto profile = doc["profile"];
      const bool fisheye = doc["model"].as<std::string>() == "opencv_fisheye";
      auto d = doc["distortion_coefficients"].as<std::vector<double>>();
      if (doc["schema"].as<int>() != 1 || doc["pixel_geometry"].as<std::string>("raw") != "raw" ||
        (!fisheye && doc["model"].as<std::string>() != "opencv_pinhole_radial_tangential") ||
        profile["width"].as<int>() != width || profile["height"].as<int>() != height ||
        profile["fourcc"].as<std::string>() != "MJPG" || std::abs(profile["fps"].as<double>() - fps) > 0.15 ||
        d.size() != (fisheye ? 4u : 5u) ||
        !std::all_of(d.begin(), d.end(), [](double v) {return std::isfinite(v);}))
      {
        throw std::invalid_argument("Gripper calibration does not match the capture profile");
      }
      const auto image_size = doc["image_size_px"].as<std::vector<int>>();
      const double rms = doc["rms_px"].as<double>();
      if (image_size != std::vector<int>{width,height} || !std::isfinite(rms) || rms < 0) {
        throw std::invalid_argument("Invalid calibration image geometry or RMS");
      }
      auto k = doc["camera_matrix"].as<std::vector<std::vector<double>>>();
      cv::Matx33d matrix;
      if (k.size() != 3) {throw std::invalid_argument("Invalid raw intrinsics");}
      for (size_t y = 0; y < 3; ++y) {
        if (k[y].size() != 3) {throw std::invalid_argument("Invalid raw intrinsics");}
        std::copy_n(k[y].begin(), 3, matrix.val + y*3);
      }
      if (!cv::checkRange(cv::Mat(matrix)) || matrix(0,0) <= 0 || matrix(1,1) <= 0) {
        throw std::invalid_argument("Invalid raw intrinsics");
      }
      info = pinhole(width, height, matrix, d, fisheye ? "equidistant" : "plumb_bob");
      if (doc["undistorted_output"]) {
        description.preserve = doc["undistorted_output"]["preserve_fov"].as<double>(0);
        description.crop = doc["undistorted_output"]["crop_valid_center"].as<bool>(false);
      }
    }
    info.header.frame_id = gripper_frame;
  }

  std::optional<Packet> read() override
  {
    pollfd ready{fd_, POLLIN, 0};
    const int status = poll(&ready, 1, 50);
    if (status < 0 && errno == EINTR) {return std::nullopt;}
    if (ready.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw DeviceDisconnected("V4L2 reported a device or stream disconnect");
    }
    if (status < 0) {throw std::system_error(errno, std::generic_category(), "V4L2 poll");}
    if (!status || !(ready.revents & POLLIN)) {return std::nullopt;}
    auto buffer = descriptor();
    if (ioctl_call(fd_, VIDIOC_DQBUF, &buffer) < 0) {
      if (errno == EAGAIN) {return std::nullopt;}
      if (errno == ENODEV || errno == ENXIO) {throw DeviceDisconnected("Microdia disappeared during dequeue");}
      throw std::system_error(errno, std::generic_category(), "V4L2 dequeue");
    }
    const auto & mapped = buffers_.at(buffer.index);
    Packet p;
    const auto domain = (buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC ?
      "v4l2_monotonic" : "v4l2_unknown";
    const auto source = static_cast<Ns>(buffer.timestamp.tv_sec)*1000000000 + buffer.timestamp.tv_usec*1000;
    p.stamp[color] = Stamp{source, steady_ns(), wall_ns(), buffer.sequence, domain};
    if (!(buffer.flags & V4L2_BUF_FLAG_ERROR) && buffer.bytesused && buffer.bytesused <= mapped.second) {
      const auto * begin = static_cast<const uint8_t *>(mapped.first);
      // The buffer returns to the driver before the processing thread decodes the JPEG.
      p.jpeg.assign(begin, begin + buffer.bytesused);
      p.staging_bytes = buffer.bytesused;
    }
    checked(fd_, VIDIOC_QBUF, &buffer, "V4L2 requeue");
    return p;
  }
private:
  static int open_device(const std::string & override, const std::string & id)
  {
    namespace fs = std::filesystem;
    std::set<std::string> candidates;
    if (!override.empty()) {
      candidates.insert(fs::canonical(override).string());
    } else {
      for (const auto & entry : fs::directory_iterator("/dev")) {
        if (entry.path().filename().string().rfind("video", 0) == 0) {
          candidates.insert(entry.path().string());
        }
      }
    }
    for (const auto & path : candidates) {
      if (!matches_usb(path, id)) {continue;}
      int fd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
      if (fd < 0) {continue;}
      if (capture_capable(fd)) {return fd;}
      close(fd);
    }
    throw DeviceDisconnected("No streaming Microdia capture device for " + id);
  }

  void configure(const YAML::Node & controls)
  {
    const std::vector<std::pair<std::string, unsigned>> ordered{
      {"auto_exposure", V4L2_CID_EXPOSURE_AUTO},
      {"exposure_time_absolute", V4L2_CID_EXPOSURE_ABSOLUTE},
      {"exposure_dynamic_framerate", V4L2_CID_EXPOSURE_AUTO_PRIORITY},
      {"power_line_frequency", V4L2_CID_POWER_LINE_FREQUENCY},
      {"white_balance_automatic", V4L2_CID_AUTO_WHITE_BALANCE},
      {"brightness", V4L2_CID_BRIGHTNESS}, {"contrast", V4L2_CID_CONTRAST},
      {"saturation", V4L2_CID_SATURATION}, {"gamma", V4L2_CID_GAMMA},
      {"sharpness", V4L2_CID_SHARPNESS}};
    for (const auto & item : controls) {
      const auto key = item.first.as<std::string>();
      if (std::none_of(ordered.begin(), ordered.end(), [&](const auto & e) {return e.first == key;})) {
        throw std::invalid_argument("Unsupported Microdia control " + key);
      }
    }
    for (const auto & entry : ordered) {
      if (!controls[entry.first]) {continue;}
      v4l2_control previous{entry.second, 0};
      checked(fd_, VIDIOC_G_CTRL, &previous, entry.first.c_str());
      original_.push_back(previous);
    }
    for (const auto & entry : ordered) {
      if (!controls[entry.first]) {continue;}
      v4l2_control previous{entry.second, 0};
      checked(fd_, VIDIOC_G_CTRL, &previous, entry.first.c_str());
      v4l2_queryctrl spec{};
      spec.id = entry.second;
      checked(fd_, VIDIOC_QUERYCTRL, &spec, entry.first.c_str());
      const auto item = controls[entry.first];
      const int requested = item.as<std::string>() == "factory_default" ? spec.default_value : item.as<int>();
      v4l2_control setting{entry.second, requested};
      if (previous.value != requested) {checked(fd_, VIDIOC_S_CTRL, &setting, entry.first.c_str());}
      checked(fd_, VIDIOC_G_CTRL, &setting, entry.first.c_str());
      if (setting.value != requested) {throw std::runtime_error("Microdia control mismatch: " + entry.first);}
    }
  }

  v4l2_buffer descriptor() const
  {
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    return buffer;
  }
  void close_device() noexcept
  {
    if (fd_ < 0) {return;}
    auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (streaming_) {ioctl_call(fd_, VIDIOC_STREAMOFF, &type);}
    for (const auto & buffer : buffers_) {munmap(buffer.first, buffer.second);}
    // Restore auto prerequisites before their dependent controls.
    for (auto setting : original_) {ioctl_call(fd_, VIDIOC_S_CTRL, &setting);}
    close(fd_);
    fd_ = -1;
  }
  int fd_ = -1;
  bool streaming_ = false;
  std::vector<std::pair<void *, size_t>> buffers_;
  std::vector<v4l2_control> original_;
};

class Synthetic final : public Source
{
public:
  explicit Synthetic(const Config & cfg) : cfg_(cfg), period_(1000000000/cfg.fps), next_(steady_ns())
  {
    setup_tf(description, cfg);
    const int width = cfg.external ? 640 : 1920;
    const int height = cfg.external ? 480 : 1080;
    // Fixed patterned workload shared with the Python transport benchmark.
    rgb_.create(height, width, CV_8UC3);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        rgb_.at<cv::Vec3b>(y,x) = {uint8_t(x/8%256), uint8_t(y/8%256), uint8_t((x+y)/16%256)};
      }
    }
    if (cfg.external) {
      depth_.create(height, width, CV_16U);
      for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
          depth_.at<uint16_t>(y,x) = x % 19 == 0 ? 0 : 800 + x % 97 + y % 31;
        }
      }
      ir_ = cv::Mat(height,width,CV_8U,cv::Scalar(88));
      description.info[color] = pinhole(width, height, {605,0,320,0,605,240,0,0,1}, {0,0,0,0,0}, "plumb_bob");
      description.info[color].header.frame_id = external_frame;
      description.info[aligned] = description.info[color];
      description.info[depth] = description.info[color];
      description.info[depth].header.frame_id = native_frame;
      description.info[left_ir] = description.info[depth];
      description.info[left_ir].header.frame_id = left_frame;
      description.info[right_ir] = description.info[depth];
      description.info[right_ir].header.frame_id = right_frame;
      if (cfg.rgb && cfg.depth) {description.transforms.push_back(tf(external_frame,native_frame,{0,0,0},{0,0,0,1}));}
      if (cfg.ir) {
        description.transforms.push_back(tf(native_frame,left_frame,{0,0,0},{0,0,0,1}));
        description.transforms.push_back(tf(native_frame,right_frame,{0,0,0},{0,0,0,1}));
      }
    } else {
      Microdia::setup_gripper_info(description, cfg, width, height, cfg.fps);
      cv::Mat bgr;
      cv::cvtColor(rgb_, bgr, cv::COLOR_RGB2BGR);
      auto bytes = std::make_shared<std::vector<uint8_t>>();
      cv::imencode(".jpg", bgr, *bytes);
      jpeg_ = bytes;
    }
  }
  std::optional<Packet> read() override
  {
    const auto wait = next_ - steady_ns();
    if (wait > 0) {
      std::this_thread::sleep_for(nanoseconds(std::min<Ns>(wait, 20000000)));
      return std::nullopt;
    }
    sequence_ += static_cast<uint64_t>(wait < -period_ ? -wait / period_ : 0);
    if (wait < -period_) {next_ += (-wait / period_) * period_;}
    const Stamp stamp{next_, steady_ns(), wall_ns(), sequence_++, "v4l2_monotonic"};
    next_ += period_;
    Packet p;
    if (!cfg_.external) {
      p.stamp[color] = stamp;
      p.fixture_jpeg = jpeg_;
      return p;
    }
    if (cfg_.rgb) {p.image[color] = rgb_; p.stamp[color] = stamp;}
    if (cfg_.depth) {p.image[depth] = depth_; p.stamp[depth] = stamp;}
    if (cfg_.ir) {
      p.image[left_ir] = p.image[right_ir] = ir_;
      p.stamp[left_ir] = p.stamp[right_ir] = stamp;
    }
    return p;
  }
private:
  Config cfg_;
  Ns period_, next_;
  uint64_t sequence_ = 0;
  cv::Mat rgb_, depth_, ir_;
  std::shared_ptr<const std::vector<uint8_t>> jpeg_;
};
}

std::unique_ptr<Source> open_source(const Config & cfg)
{
  if (cfg.synthetic) {return std::make_unique<Synthetic>(cfg);}
  if (cfg.external) {return std::make_unique<RealSense>(cfg);}
  return std::make_unique<Microdia>(cfg);
}

cv::Mat sdk_image(const rs2::video_frame & frame, int type)
{
  return cv::Mat(frame.get_height(), frame.get_width(), type, const_cast<void *>(frame.get_data()),
    frame.get_stride_in_bytes());
}
}
