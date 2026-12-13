#pragma once

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <opencv2/core.hpp>

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace remibot
{
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Cloud = sensor_msgs::msg::PointCloud2;
using Ns = int64_t;
struct Stamp
{
  Ns source, arrival, wall;
  uint64_t sequence;
  std::string domain;
};
struct Time
{
  Stamp stamp;
  Ns ros, capture;
  std::string conversion;
};
class Clock
{
public:
  std::optional<Time> convert(const Stamp & sample, Ns ros_at_arrival);
private:
  std::deque<Ns> offsets_;
  std::optional<std::pair<Ns, Ns>> last_hardware_;
  Ns last_ros_ = 0;
};
class Pairs
{
public:
  explicit Pairs(Ns slop) : slop_(slop) {}
  std::optional<std::pair<Ns, Ns>> push(size_t index, Ns stamp);
  std::array<uint64_t, 2> unmatched{};
private:
  Ns slop_;
  std::array<std::deque<Ns>, 2> queues_;
};

Info pinhole(int width, int height, const cv::Matx33d & matrix, std::vector<double> d,
             const std::string & model);
bool jpeg_has_geometry(const std::vector<uint8_t> & bytes, unsigned width, unsigned height);
Info resized(const Info & info, int width, int height);
std::unique_ptr<Image> copy_image(const cv::Mat & pixels, const std::string & encoding);
std::unique_ptr<Image> make_image(int width, int height, int bytes, const std::string & encoding);
cv::Mat view(Image & image, int type);

class DepthGeometry
{
public:
  DepthGeometry(const Info & rgb, std::array<float, 3> native_z_row, float native_tz, float scale);
  std::unique_ptr<Image> metric(const cv::Mat & raw, bool registered) const;
  std::unique_ptr<Cloud> cloud(const Image & aligned, const cv::Mat & rgb, int stride,
                               const std::vector<double> & crop) const;
private:
  cv::Mat rays_, inverse_;
  float translation_, scale_;
};
class TemporalDepth
{
public:
  // Invalid pixels clear history. Delta is in Z16 units and no persistence fills holes.
  cv::Mat update(const cv::Mat & raw, float alpha, uint16_t delta);
private:
  cv::Mat history_, output_;
};
struct Rectifier
{
  Info info;
  cv::Mat first, second;
};
Rectifier rectifier(const Info & raw, double preserve, bool crop);
}
