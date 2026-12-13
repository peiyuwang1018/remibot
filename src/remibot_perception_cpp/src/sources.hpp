#pragma once

#include "products.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <librealsense2/rs.hpp>

#include <stdexcept>

namespace remibot
{
enum Channel {color, depth, aligned, left_ir, right_ir, rectified, ai, count};
using Transform = geometry_msgs::msg::TransformStamped;
struct Packet
{
  std::array<cv::Mat, count> image;
  std::array<std::optional<Stamp>, count> stamp;
  std::optional<Stamp> rgb_association;
  rs2::frameset lease;
  std::vector<uint8_t> jpeg;
  std::shared_ptr<const std::vector<uint8_t>> fixture_jpeg;
  const std::vector<uint8_t> & jpeg_bytes() const {return fixture_jpeg ? *fixture_jpeg : jpeg;}
  size_t staging_bytes = 0;
};
struct Config
{
  bool external = false, synthetic = false, rgb = true, depth = true, ir = false;
  int fps = 30;
  std::string serial, device, gripper_config, calibration, mounts;
};
struct Description
{
  std::array<Info, count> info;
  std::vector<Transform> transforms;
  std::array<float, 3> native_z_row{0, 0, 1};
  float native_tz = 0, scale = 0.001f;
  double preserve = 0;
  bool crop = false;
};
class DeviceDisconnected : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};
class Source
{
public:
  virtual ~Source() = default;
  virtual std::optional<Packet> read() = 0;
  Description description;
};
std::unique_ptr<Source> open_source(const Config & cfg);
cv::Mat sdk_image(const rs2::video_frame & frame, int type);
Ns steady_ns();
Ns wall_ns();
}
