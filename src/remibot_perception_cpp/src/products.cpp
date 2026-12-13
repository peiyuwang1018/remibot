#include "products.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace remibot
{
std::optional<Time> Clock::convert(const Stamp & s, Ns ros_at_arrival)
{
  Ns captured = s.arrival;
  std::string conversion = "arrival";
  if (s.domain == "v4l2_monotonic") {
    captured = s.source;
    conversion = "host_monotonic";
  } else if ((s.domain == "global_time" || s.domain == "system_time") &&
    std::abs(s.wall - s.source) < 60000000000LL)
  {
    captured = s.arrival + s.source - s.wall;
    conversion = "unix_host_anchor";
  } else if (s.domain == "hardware_clock" && s.source >= 0) {
    if (last_hardware_ && (s.source < last_hardware_->first ||
      std::abs((s.source - last_hardware_->first) - (s.arrival - last_hardware_->second)) > 2000000000LL))
    {
      offsets_.clear();
    }
    last_hardware_ = {s.source, s.arrival};
    if (offsets_.size() == 150) {offsets_.pop_front();}
    offsets_.push_back(s.arrival - s.source);
    captured = s.source + *std::min_element(offsets_.begin(), offsets_.end());
    conversion = "hardware_recent_minimum_arrival_offset";
  }
  captured = std::min(captured, s.arrival);
  const Ns ros = ros_at_arrival - (s.arrival - captured);
  if (ros <= last_ros_) {return std::nullopt;}
  last_ros_ = ros;
  return Time{s, ros, captured, conversion};
}

std::optional<std::pair<Ns, Ns>> Pairs::push(size_t index, Ns stamp)
{
  auto & own = queues_.at(index);
  auto & other = queues_[1 - index];
  while (!other.empty() && other.front() < stamp - slop_) {
    other.pop_front();
    ++unmatched[1 - index];
  }
  auto match = std::min_element(other.begin(), other.end(), [stamp](Ns a, Ns b) {
    return std::abs(a - stamp) < std::abs(b - stamp);
  });
  if (match != other.end() && std::abs(*match - stamp) <= slop_) {
    const auto pair = index == 0 ? std::make_pair(stamp, *match) : std::make_pair(*match, stamp);
    other.erase(match);
    return pair;
  }
  if (own.size() == 8) {own.pop_front(); ++unmatched[index];}
  own.push_back(stamp);
  return std::nullopt;
}

Info pinhole(int width, int height, const cv::Matx33d & k, std::vector<double> d,
             const std::string & model)
{
  Info info;
  info.width = width;
  info.height = height;
  info.d = std::move(d);
  info.distortion_model = model;
  std::copy_n(k.val, 9, info.k.begin());
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {k(0,0), k(0,1), k(0,2), 0, k(1,0), k(1,1), k(1,2), 0, 0, 0, 1, 0};
  return info;
}

bool jpeg_has_geometry(const std::vector<uint8_t> & bytes, unsigned width, unsigned height)
{
  if (bytes.size() < 4 || bytes[0] != 0xff || bytes[1] != 0xd8) {return false;}
  // Parse only header segments up to SOF. Validating scan data requires a decoder.
  for (size_t i = 2; i + 4 <= bytes.size();) {
    if (bytes[i++] != 0xff) {return false;}
    while (i < bytes.size() && bytes[i] == 0xff) {++i;}
    if (i + 2 >= bytes.size()) {return false;}
    const auto marker = bytes[i++];
    if (marker == 0xda || marker == 0xd9) {return false;}
    const size_t size = (size_t(bytes[i]) << 8) | bytes[i+1];
    if (size < 2 || size > bytes.size()-i) {return false;}
    if (marker >= 0xc0 && marker <= 0xcf && marker != 0xc4 && marker != 0xc8 && marker != 0xcc) {
      return size >= 8 && ((unsigned(bytes[i+3]) << 8) | bytes[i+4]) == height &&
        ((unsigned(bytes[i+5]) << 8) | bytes[i+6]) == width;
    }
    i += size;
  }
  return false;
}

Info resized(const Info & info, int width, int height)
{
  Info out = info;
  const double sx = static_cast<double>(width) / info.width;
  const double sy = static_cast<double>(height) / info.height;
  out.width = width;
  out.height = height;
  if (out.k[0] == 0) {return out;}
  for (size_t i = 0; i < 4; ++i) {out.p[i] *= sx; out.p[4+i] *= sy;}
  for (size_t i = 0; i < 3; ++i) {out.k[i] *= sx; out.k[3+i] *= sy;}
  out.k[2] += (sx - 1) / 2;
  out.k[5] += (sy - 1) / 2;
  out.p[2] = out.k[2];
  out.p[6] = out.k[5];
  return out;
}

std::unique_ptr<Image> make_image(int width, int height, int bytes, const std::string & encoding)
{
  auto out = std::make_unique<Image>();
  out->width = width;
  out->height = height;
  out->step = width * bytes;
  out->encoding = encoding;
  out->data.resize(static_cast<size_t>(out->step) * height);
  return out;
}
cv::Mat view(Image & image, int type)
{
  return cv::Mat(image.height, image.width, type, image.data.data(), image.step);
}
std::unique_ptr<Image> copy_image(const cv::Mat & pixels, const std::string & encoding)
{
  auto out = make_image(pixels.cols, pixels.rows, pixels.elemSize(), encoding);
  pixels.copyTo(view(*out, pixels.type()));
  return out;
}

DepthGeometry::DepthGeometry(const Info & rgb, std::array<float, 3> row, float tz, float scale)
: translation_(tz), scale_(scale)
{
  const cv::Matx33d k(rgb.k.data());
  std::vector<cv::Point2f> pixels;
  for (unsigned y = 0; y < rgb.height; ++y) {
    for (unsigned x = 0; x < rgb.width; ++x) {pixels.emplace_back(x, y);}
  }
  std::vector<cv::Point2f> rays;
  if (std::all_of(rgb.d.begin(), rgb.d.end(), [](double v) {return v == 0;})) {
    rays.reserve(pixels.size());
    for (const auto & p : pixels) {rays.emplace_back((p.x-k(0,2))/k(0,0), (p.y-k(1,2))/k(1,1));}
  } else if (rgb.distortion_model == "equidistant") {
    cv::fisheye::undistortPoints(pixels, rays, k, rgb.d);
  } else {
    cv::undistortPoints(pixels, rays, k, rgb.d);
  }
  rays_ = cv::Mat(rays, true).reshape(2, rgb.height);
  inverse_.create(rgb.height, rgb.width, CV_32F);
  for (int y = 0; y < inverse_.rows; ++y) {
    for (int x = 0; x < inverse_.cols; ++x) {
      auto r = rays_.at<cv::Vec2f>(y, x);
      const float factor = row[0]*r[0] + row[1]*r[1] + row[2];
      if (!std::isfinite(r[0]) || !std::isfinite(r[1]) || factor <= 1e-8f ||
        std::abs(r[0]) > 1e4f || std::abs(r[1]) > 1e4f)
      {
        inverse_.at<float>(y, x) = std::numeric_limits<float>::quiet_NaN();
      } else {
        inverse_.at<float>(y, x) = 1.0f / factor;
      }
    }
  }
}

std::unique_ptr<Image> DepthGeometry::metric(const cv::Mat & raw, bool registered) const
{
  if (raw.type() != CV_16U || (registered && raw.size() != inverse_.size())) {
    throw std::invalid_argument("Invalid Z16 depth raster");
  }
  auto image = make_image(raw.cols, raw.rows, 4, "32FC1");
  auto output = view(*image, CV_32F);
  for (int y = 0; y < raw.rows; ++y) {
    const auto * src = raw.ptr<uint16_t>(y);
    auto * dst = output.ptr<float>(y);
    const auto * inverse = registered ? inverse_.ptr<float>(y) : nullptr;
    for (int x = 0; x < raw.cols; ++x) {
      const float z = src[x] * scale_ - (registered ? translation_ : 0);
      dst[x] = src[x] && z > 0 ? z * (inverse ? inverse[x] : 1) : std::numeric_limits<float>::quiet_NaN();
    }
  }
  return image;
}

std::unique_ptr<Cloud> DepthGeometry::cloud(const Image & aligned, const cv::Mat & rgb, int stride,
                                           const std::vector<double> & crop) const
{
  if (rgb.size() != rays_.size() || aligned.width != static_cast<unsigned>(rgb.cols) ||
    aligned.height != static_cast<unsigned>(rgb.rows) || stride < 1 ||
    (!crop.empty() && crop.size() != 6))
  {
    throw std::invalid_argument("Invalid cloud raster, stride or crop");
  }
  auto out = std::make_unique<Cloud>();
  out->height = 1;
  out->is_dense = true;
  out->point_step = 16;
  for (const auto * field : {"x", "y", "z", "rgb"}) {
    sensor_msgs::msg::PointField spec;
    spec.name = field;
    spec.offset = out->fields.size() * 4;
    spec.datatype = sensor_msgs::msg::PointField::FLOAT32;
    spec.count = 1;
    out->fields.push_back(spec);
  }
  out->data.reserve(static_cast<size_t>((rgb.rows+stride-1)/stride) * ((rgb.cols+stride-1)/stride) * 16);
  for (int y = 0; y < rgb.rows; y += stride) {
    const auto * ray = rays_.ptr<cv::Vec2f>(y);
    const auto * color = rgb.ptr<cv::Vec3b>(y);
    for (int x = 0; x < rgb.cols; x += stride) {
      float z;
      std::memcpy(&z, aligned.data.data() + y * aligned.step + 4*x, 4);
      if (!std::isfinite(z) || z <= 0) {continue;}
      const float xyz[] = {ray[x][0] * z, ray[x][1] * z, z};
      if (!crop.empty() && (xyz[0] < crop[0] || xyz[0] > crop[1] ||
        xyz[1] < crop[2] || xyz[1] > crop[3] || z < crop[4] || z > crop[5]))
      {
        continue;
      }
      const uint32_t packed = (uint32_t(color[x][0]) << 16) | (uint32_t(color[x][1]) << 8) | color[x][2];
      const size_t offset = out->data.size();
      out->data.resize(offset + 16);
      std::memcpy(out->data.data() + offset, xyz, 12);
      std::memcpy(out->data.data() + offset + 12, &packed, 4);
    }
  }
  out->row_step = out->data.size();
  out->width = out->row_step / 16;
  return out;
}

cv::Mat TemporalDepth::update(const cv::Mat & raw, float alpha, uint16_t delta)
{
  if (raw.size() != history_.size()) {history_ = cv::Mat::zeros(raw.size(), CV_32F);}
  output_.create(raw.size(), CV_16U);
  for (int y = 0; y < raw.rows; ++y) {
    const auto * input = raw.ptr<uint16_t>(y);
    auto * history = history_.ptr<float>(y);
    auto * output = output_.ptr<uint16_t>(y);
    for (int x = 0; x < raw.cols; ++x) {
      const float current = input[x];
      if (!current || !history[x] || std::abs(current - history[x]) > delta) {history[x] = current;}
      else {history[x] = alpha * current + (1 - alpha) * history[x];}
      output[x] = cv::saturate_cast<uint16_t>(history[x]);
    }
  }
  return output_;
}

Rectifier rectifier(const Info & raw, double preserve, bool crop)
{
  if (raw.k[0] <= 0 || raw.k[4] <= 0 || !std::isfinite(preserve) || preserve < 0 || preserve > 1) {
    throw std::invalid_argument("Invalid rectification inputs");
  }
  const cv::Size size(raw.width, raw.height);
  const cv::Matx33d k(raw.k.data());
  cv::Matx33d out;
  Rectifier r;
  cv::Mat map_x, map_y;
  if (raw.distortion_model == "equidistant") {
    cv::fisheye::estimateNewCameraMatrixForUndistortRectify(k, raw.d, size, cv::Matx33d::eye(), out, preserve);
    cv::fisheye::initUndistortRectifyMap(k, raw.d, cv::Matx33d::eye(), out, size, CV_32FC1, map_x, map_y);
  } else {
    auto matrix = cv::getOptimalNewCameraMatrix(k, raw.d, size, preserve, size, nullptr, false);
    std::copy_n(matrix.ptr<double>(), 9, out.val);
    cv::initUndistortRectifyMap(k, raw.d, cv::Matx33d::eye(), out, size, CV_32FC1, map_x, map_y);
  }
  if (!cv::checkRange(cv::Mat(out)) || out(0,0) <= 0 || out(1,1) <= 0) {
    throw std::invalid_argument("Rectification produced invalid intrinsics");
  }
  cv::Mat valid = (map_x >= 0) & (map_x <= size.width-1) & (map_y >= 0) & (map_y <= size.height-1);
  if (!cv::countNonZero(valid)) {throw std::invalid_argument("No valid rectified pixels");}
  cv::Rect region(0, 0, size.width, size.height);
  if (crop) {
    cv::Mat invalid, integral;
    cv::compare(valid, 0, invalid, cv::CMP_EQ);
    cv::integral(invalid, integral, CV_32S);
    const auto centered = [&](int width) {
        const int height = std::max(1, static_cast<int>(std::nearbyint(
          width * static_cast<double>(size.height) / size.width)));
        return cv::Rect((size.width-width)/2, (size.height-height)/2, width, height);
      };
    int low = 0, high = size.width;
    while (low < high) {
      const auto box = centered((low+high+1)/2);
      const int x = box.x, y = box.y, w = box.width, h = box.height;
      const int bad = (integral.at<int>(y+h,x+w) - integral.at<int>(y,x+w)) -
        (integral.at<int>(y+h,x) - integral.at<int>(y,x));
      if (bad) {high = w-1;} else {low = w;}
    }
    if (!low) {throw std::invalid_argument("No valid centered rectified crop");}
    region = centered(low);
  }
  cv::convertMaps(map_x(region), map_y(region), r.first, r.second, CV_16SC2);
  out(0,2) -= region.x;
  out(1,2) -= region.y;
  r.info = pinhole(region.width, region.height, out, std::vector<double>(5, 0), "plumb_bob");
  return r;
}
}
