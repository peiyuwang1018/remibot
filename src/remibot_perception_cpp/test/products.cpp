#include "products.hpp"
#include "recovery.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>

using namespace remibot;
namespace
{
Info camera()
{
  return pinhole(4, 2, {2,0,1.5,0,2,0.5,0,0,1}, {0,0,0,0,0}, "plumb_bob");
}
float sample_at(const Image & im, size_t i)
{
  float value;
  std::memcpy(&value, im.data.data()+4*i, 4);
  return value;
}
}
TEST(Products, RowStrideAndRGBBytes)
{
  cv::Mat source(2, 8, CV_8UC3, cv::Scalar(10,20,30));
  const auto cropped = source(cv::Rect(1,0,4,2));
  ASSERT_FALSE(cropped.isContinuous());
  const auto message = copy_image(cropped, "rgb8");
  EXPECT_EQ(message->step, 12u);
  EXPECT_EQ(message->data.size(), 24u);
  EXPECT_EQ(message->data[14], 30u);
}

TEST(Products, NativeAndRegisteredOpticalDepth)
{
  DepthGeometry geometry(camera(), {0.1f, 0, 1}, -0.02f, 0.001f);
  cv::Mat raw(2, 4, CV_16U, cv::Scalar(1000));
  raw.at<uint16_t>(0,1) = 0;
  auto native = geometry.metric(raw, false);
  auto aligned = geometry.metric(raw, true);
  EXPECT_EQ(native->encoding, "32FC1");
  EXPECT_EQ(native->step, 16u);
  EXPECT_FLOAT_EQ(sample_at(*native,0), 1.0f);
  EXPECT_NEAR(sample_at(*aligned,0), 1.02f/0.925f, 1e-6);
  EXPECT_TRUE(std::isnan(sample_at(*native,1)));
  EXPECT_TRUE(std::isnan(sample_at(*aligned,1)));
  const cv::Mat rgb(2,4,CV_8UC3,cv::Scalar(10,20,30));
  const auto cloud = geometry.cloud(*aligned, rgb, 2, {-2,0,-1,1,0.5,2});
  ASSERT_EQ(cloud->width, 1u);
  ASSERT_EQ(cloud->row_step, 16u);
  float xyz[3];
  uint32_t color;
  std::memcpy(xyz, cloud->data.data(), sizeof(xyz));
  std::memcpy(&color, cloud->data.data()+12, 4);
  EXPECT_FLOAT_EQ(xyz[2], sample_at(*aligned,0));
  EXPECT_NEAR(xyz[0]/xyz[2], -0.75f, 1e-6);
  EXPECT_EQ(color, 0x0a141eu);
}
TEST(Products, TemporalKeepsInvalidAndPreservesMotionEdges)
{
  TemporalDepth t;
  cv::Mat raw(1,3,CV_16U);
  raw.at<uint16_t>(0,0)=1000; raw.at<uint16_t>(0,1)=1000; raw.at<uint16_t>(0,2)=1000;
  t.update(raw, 0.5, 20);
  raw.at<uint16_t>(0,0)=1010; raw.at<uint16_t>(0,1)=0; raw.at<uint16_t>(0,2)=1050;
  auto out = t.update(raw, 0.5, 20);
  EXPECT_EQ(out.at<uint16_t>(0,0), 1005);
  EXPECT_EQ(out.at<uint16_t>(0,1), 0);
  EXPECT_EQ(out.at<uint16_t>(0,2), 1050);
  raw.at<uint16_t>(0,1)=1010;
  EXPECT_EQ(t.update(raw, 0.5, 20).at<uint16_t>(0,1), 1010);
}
TEST(Products, CameraInfoResizingAndFisheye)
{
  const auto scaled = resized(camera(), 8, 4);
  EXPECT_DOUBLE_EQ(scaled.k[0], 4);
  EXPECT_DOUBLE_EQ(scaled.k[2], 3.5);
  EXPECT_DOUBLE_EQ(scaled.p[2], 3.5);
  auto raw = pinhole(640, 480, {420,0,312,0,420,239,0,0,1}, {-0.03,0,0,0}, "equidistant");
  const auto maps = rectifier(raw, 0.5, true);
  EXPECT_EQ(maps.info.width, static_cast<unsigned>(maps.first.cols));
  EXPECT_EQ(maps.info.height, static_cast<unsigned>(maps.first.rows));
  EXPECT_EQ(maps.info.distortion_model, "plumb_bob");
  EXPECT_EQ(maps.info.d, std::vector<double>(5,0));
}
TEST(Timing, TimestampDomainsAndBoundedPairing)
{
  Clock clock;
  auto a = clock.convert({900,1000,5000,10,"v4l2_monotonic"}, 10000);
  ASSERT_TRUE(a);
  EXPECT_EQ(a->ros, 9900);
  EXPECT_FALSE(clock.convert({850,1000,5000,11,"v4l2_monotonic"}, 10000));
  auto b = clock.convert({5050,1200,5200,12,"global_time"}, 10200);
  ASSERT_TRUE(b);
  EXPECT_EQ(b->ros, 10050);
  Pairs sync(40);
  EXPECT_FALSE(sync.push(0, 105));
  EXPECT_FALSE(sync.push(0, 120));
  auto nearest = sync.push(1, 117);
  ASSERT_TRUE(nearest);
  EXPECT_EQ(nearest->first, 120);
  EXPECT_EQ(nearest->second, 117);
  for (int i = 0; i < 10; ++i) {sync.push(0, 300+i);}
  EXPECT_EQ(sync.unmatched[0], 3u);
}

TEST(Products, ResizeScalesAllSupportedGripperRasters)
{
  const auto original = pinhole(1920,1080,{1100,0,939,0,1100,616,0,0,1},{0,0,0,0},"equidistant");
  for (const int width : {1920,1280,960,640,320}) {
    const auto out = resized(original, width, width*9/16);
    const double scale = width/1920.0;
    EXPECT_EQ(out.width, static_cast<unsigned>(width));
    EXPECT_EQ(out.height, static_cast<unsigned>(width*9/16));
    EXPECT_NEAR(out.k[2], (939.0+0.5)*scale-0.5, 1e-8);
    EXPECT_NEAR(out.k[5], (616.0+0.5)*scale-0.5, 1e-8);
    EXPECT_NEAR(out.k[0], 1100*scale, 1e-8);
    EXPECT_EQ(out.d, original.d);
  }
}

TEST(Recovery, BoundedBackoffAndInjectedWindowValidation)
{
  Backoff backoff(50,150,4);
  EXPECT_EQ(backoff.retry()->count(), 50);
  EXPECT_EQ(backoff.retry()->count(), 100);
  EXPECT_EQ(backoff.retry()->count(), 150);
  EXPECT_EQ(backoff.retry()->count(), 150);
  EXPECT_FALSE(backoff.retry());
  backoff.reset();
  EXPECT_EQ(backoff.retry()->count(), 50);
  const FaultPlan schedule("disconnect:20:10,invalid:40:1");
  EXPECT_FALSE(schedule.has("disconnect", 19000000));
  EXPECT_TRUE(schedule.has("disconnect", 20000000));
  EXPECT_FALSE(schedule.has("disconnect", 30000000));
  EXPECT_THROW(FaultPlan("invalid:20:10,timeout:25:1"), std::invalid_argument);
  const std::vector<uint8_t> header{0xff,0xd8,0xff,0xc0,0,8,8,0,2,0,4,3};
  EXPECT_TRUE(jpeg_has_geometry(header, 4,2));
  EXPECT_FALSE(jpeg_has_geometry(header, 4,3));
  EXPECT_FALSE(jpeg_has_geometry({0xff,0xd8,0xff,0xc0,0xff,0xff},4,2));
}
