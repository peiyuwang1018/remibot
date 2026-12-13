#include "products.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace
{
template<typename F>
void measure(const std::string & stage, int frames, F function)
{
  using namespace std::chrono;
  std::vector<double> samples;
  samples.reserve(frames);
  size_t check = 0;
  for (int i = -10; i < frames; ++i) {
    const auto start = steady_clock::now();
    check += function();
    const auto ms = duration<double, std::milli>(steady_clock::now()-start).count();
    if (i >= 0) {samples.push_back(ms);}
  }
  std::sort(samples.begin(), samples.end());
  const auto p = [&](double f) {
      const auto index = f*(samples.size()-1);
      const auto low = static_cast<size_t>(index);
      return samples[low] + (index-low)*(samples[static_cast<size_t>(std::ceil(index))]-samples[low]);
    };
  std::cout << stage << ',' << frames << ',' << p(0.5) << ',' << p(0.95) << ',' << check << '\n';
}
}
int main(int argc, char ** argv)
{
  using namespace remibot;
  try {
    if (argc > 3) {throw std::invalid_argument("Usage: perception_compute [synthetic|recording_dir] [iterations]");}
    const std::string input = argc >= 2 ? argv[1] : "synthetic";
    const int frames = argc == 3 ? std::stoi(argv[2]) : 300;
    if (frames < 1 || frames > 10000) {throw std::invalid_argument("Invalid iteration count");}
    cv::setNumThreads(1);
    Info info = pinhole(640, 480, {605,0,320,0,605,240,0,0,1}, {0,0,0,0,0}, "plumb_bob");
    cv::Mat rgb(480, 640, CV_8UC3, cv::Scalar(128,91,5));
    cv::Mat registered(480, 640, CV_16U, cv::Scalar(900));
    cv::Mat native = registered;
    std::array<float, 3> row{0,0,1};
    float translation = 0, scale = 0.001f;
    if (input != "synthetic") {
      const std::filesystem::path dir(input);
      const auto metadata = YAML::LoadFile((dir/"metadata.json").string());
      const auto intr = metadata["intrinsics"]["rgb"];
      const auto d = intr["coefficients"].as<std::vector<double>>();
      if (std::any_of(d.begin(), d.end(), [](double v) {return v != 0;})) {
        throw std::invalid_argument("Recorded benchmark reader expects zero RGB distortion");
      }
      const auto fx=intr["fx"].as<double>(), fy=intr["fy"].as<double>(),
        cx=intr["ppx"].as<double>(), cy=intr["ppy"].as<double>();
      info = pinhole(intr["width"].as<int>(), intr["height"].as<int>(), {fx,0,cx,0,fy,cy,0,0,1}, d, "plumb_bob");
      const auto pose = metadata["rgb_to_native_depth_extrinsics"];
      const auto rot = pose["rotation_column_major"].as<std::vector<float>>();
      row = {rot.at(2),rot.at(5),rot.at(8)};
      translation = pose["translation_m"].as<std::vector<float>>().at(2);
      scale = metadata["depth_scale_m_per_unit"].as<float>();
      rgb = cv::imread((dir/"rgb.png").string());
      cv::cvtColor(rgb, rgb, cv::COLOR_BGR2RGB);
      registered = cv::imread((dir/"aligned_depth_z16.png").string(), cv::IMREAD_UNCHANGED);
      // The experiment saves native as NPY. The registered Z16 samples still carry
      // native-axis values, so the benchmark uses that raster for the native scaling kernel.
      native = registered;
    } else {
      registered.col(0).setTo(0);
    }
    DepthGeometry geometry(info, row, translation, scale);
    const auto metric = geometry.metric(registered, true);
    std::cout << std::fixed << std::setprecision(6) << "stage,iterations,p50_ms,p95_ms,output_bytes_checksum\n";
    measure("rgb_pack", frames, [&] {return copy_image(rgb, "rgb8")->data.size();});
    measure("native_metric", frames, [&] {return geometry.metric(native, false)->data.size();});
    measure("aligned_metric", frames, [&] {return geometry.metric(registered, true)->data.size();});
    measure("cloud_stride_1", frames, [&] {return geometry.cloud(*metric, rgb, 1, {})->data.size();});
    measure("cloud_stride_2", frames, [&] {return geometry.cloud(*metric, rgb, 2, {})->data.size();});
  } catch (const std::exception & exc) {
    std::cerr << exc.what() << '\n';
    return 1;
  }
}
