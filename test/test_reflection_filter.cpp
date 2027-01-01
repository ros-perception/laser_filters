/*
 *  Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, NandoMadrid (ROS2D2)
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the conditions in the LICENSE
 *  file of this package are met.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "laser_filters/reflection_filter.h"

using sensor_msgs::msg::LaserScan;

namespace
{
constexpr int N = 720;
constexpr double INC = 2.0 * M_PI / N;

struct Thing { int ray, rays; double distance, intensity; };

LaserScan scan(const std::vector<Thing> & things, double time = 0.0, double wall = 3.0, double wall_q = 15.0)
{
  LaserScan m;
  m.header.frame_id = "laser";
  m.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((100.0 + time) * 1e9)));
  m.angle_min = -M_PI;
  m.angle_increment = INC;
  m.angle_max = m.angle_min + (N - 1) * INC;
  m.range_max = 12.0;
  m.ranges.assign(N, wall);
  m.intensities.assign(N, wall_q);
  for (const auto & t : things) {
    for (int i = t.ray; i < t.ray + t.rays; ++i) {
      m.ranges[i] = t.distance;
      m.intensities[i] = t.intensity;
    }
  }
  return m;
}

laser_filters::ReflectionSettings settings()
{
  laser_filters::ReflectionSettings s;
  s.max_intensity = 6.0;
  return s;
}

int removed(const std::vector<bool> & out) {return std::count(out.begin(), out.end(), true);}

int removedAlone(const LaserScan & m) {return removed(laser_filters::ReflectionDetector(settings()).detect(m));}

int raysOf(double width, double distance) {return static_cast<int>(width / distance / INC) + 1;}

// How many rays go in each scan, one every 0.1 s
std::vector<int> run(const std::vector<std::vector<Thing>> & scans)
{
  laser_filters::ReflectionDetector d(settings());
  std::vector<int> out;
  for (size_t i = 0; i < scans.size(); ++i) {out.push_back(removed(d.detect(scan(scans[i], i * 0.1))));}
  return out;
}

// A weak speck of 2 rays at (X, Y) in the room, seen by a lidar at (x, 0) looking along +x
Thing at(double X, double Y, double x, double intensity = 3)
{
  return {static_cast<int>(std::lround((std::atan2(Y, X - x) + M_PI) / INC)), 2, std::hypot(X - x, Y), intensity};
}

tf2::Transform pose(double x, double yaw = 0.0, bool upside_down = false)
{
  tf2::Quaternion q;
  q.setRPY(upside_down ? M_PI : 0.0, 0.0, yaw);
  return tf2::Transform(q, tf2::Vector3(x, 0.0, 0.1));
}

// The lidar drives 0.4 m along x at 0.25 m/s
std::vector<int> drive(const std::function<std::vector<Thing>(double, int)> & things, bool with_pose = true)
{
  laser_filters::ReflectionDetector d(settings());
  std::vector<int> out;
  for (int i = 0; i < 17; ++i) {
    const double x = 0.025 * i;
    const tf2::Transform p = pose(x);
    out.push_back(removed(d.detect(scan(things(x, i), i * 0.1), with_pose ? &p : nullptr)));
  }
  return out;
}
}  // namespace

TEST(ReflectionFilter, RemovesNearWeakAndNarrow)
{
  const auto out = laser_filters::ReflectionDetector(settings()).detect(scan({{400, 2, 0.41, 3}}));
  EXPECT_EQ(removed(out), 2);
  EXPECT_TRUE(out[400] && out[401]);
  EXPECT_EQ(removedAlone(scan({{400, 4, 0.41, 4}, {100, 2, 0.35, 2}})), 6);
}

TEST(ReflectionFilter, KeepsWhateverMissesOneOfTheThree)
{
  EXPECT_EQ(removedAlone(scan({{400, 2, 1.2, 3}})), 0);                      // far
  EXPECT_EQ(removedAlone(scan({{400, 2, 0.41, 12}})), 0);                    // strong: a metal leg
  EXPECT_EQ(removedAlone(scan({{400, raysOf(0.09, 0.44), 0.44, 2}})), 0);    // wide: a black shoe
}

TEST(ReflectionFilter, WeakRaysJoinedToAThingArePartOfIt)
{
  EXPECT_EQ(removedAlone(scan({{400, 2, 0.41, 3}, {402, 6, 0.42, 14}})), 0);
}

TEST(ReflectionFilter, WithoutIntensitiesNothingIsRemoved)
{
  LaserScan m = scan({{400, 2, 0.41, 0}}, 0.0, 3.0, 0.0);
  EXPECT_EQ(removedAlone(m), 0);
  m.intensities.clear();
  EXPECT_EQ(removedAlone(m), 0);
  EXPECT_EQ(removedAlone(LaserScan()), 0);
}

TEST(ReflectionFilter, AThingAcrossTheEndsOfTheCircleIsMeasuredWhole)
{
  // 7 + 7 rays at 0.41 m: 2.5 cm on each side, 5 cm together. With nothing to compare with, it is kept
  EXPECT_EQ(removedAlone(scan({{0, 7, 0.41, 3}, {N - 7, 7, 0.41, 3}})), 0);
  EXPECT_EQ(removedAlone(scan({{0, 7, 0.41, 3}})), 7);
}

TEST(ReflectionFilter, ADoubtfulWidthMustStay)
{
  const int w = raysOf(0.04, 0.44);
  const std::vector<Thing> ghost{{400, w, 0.44, 4}}, clear;
  // It flickers: removed every time
  for (int n : run({clear, clear, ghost, clear, ghost, ghost, clear, clear, ghost})) {EXPECT_TRUE(n == 0 || n == w);}
  EXPECT_EQ(run({clear, clear, ghost, clear, ghost, ghost, clear, clear, ghost})[8], w);
  // It stays, coming nearer: kept from the third scan on
  std::vector<std::vector<Thing>> leg{clear, clear, clear};
  for (int i = 0; i < 5; ++i) {leg.push_back({{400 + i, w, 0.44 - 0.02 * i, 3}});}
  const auto out = run(leg);
  EXPECT_EQ(out[3], w);
  EXPECT_EQ(out[4], w);
  EXPECT_EQ(out[5] + out[6] + out[7], 0);
}

TEST(ReflectionFilter, AfterAGapADoubtfulThingIsKept)
{
  laser_filters::ReflectionDetector d(settings());
  for (double t : {0.0, 0.1, 0.2}) {d.detect(scan({}, t));}
  EXPECT_EQ(removed(d.detect(scan({{400, raysOf(0.04, 0.44), 0.44, 3}}, 1.5))), 0);
}

TEST(ReflectionFilter, AThinDarkLegIsGivenBackOnceTheLidarHasMoved)
{
  const auto out = drive([](double x, int) {return std::vector<Thing>{at(0.9, 0.1, x)};});
  EXPECT_EQ(out[13] + out[14] + out[15] + out[16], 0);
  const auto without = drive([](double x, int) {return std::vector<Thing>{at(0.9, 0.1, x)};}, false);
  EXPECT_EQ(without[16], 2);
}

TEST(ReflectionFilter, ASpeckThatTravelsWithTheLidarIsAReflection)
{
  for (int n : drive([](double, int) {return std::vector<Thing>{{400, 2, 0.41, 3}};})) {EXPECT_EQ(n, 2);}
}

TEST(ReflectionFilter, ASpeckWhereEarlierScansWentThroughIsAReflection)
{
  const auto out = drive([](double x, int i) {
        return i % 4 == 3 ? std::vector<Thing>{at(x + 0.45, 0.1, x)} : std::vector<Thing>{};
      });
  EXPECT_EQ(out[3] + out[7] + out[11] + out[15], 8);
}

TEST(ReflectionFilter, StandingStillThePlaceSaysNothing)
{
  laser_filters::ReflectionDetector d(settings());
  const tf2::Transform p = pose(0.35);
  for (int i = 0; i < 20; ++i) {EXPECT_EQ(removed(d.detect(scan({at(0.9, 0.1, 0.35)}, i * 0.1), &p)), 2);}
}

TEST(ReflectionFilter, AnUpsideDownLidarSeesTheSamePlaces)
{
  laser_filters::ReflectionDetector d(settings());
  int last = -1;
  for (int i = 0; i < 17; ++i) {
    const double x = 0.025 * i;
    const tf2::Transform p = pose(x, 0.0, true);
    last = removed(d.detect(scan({at(0.9, -0.1, x)}, i * 0.1), &p));       // +0.1 in the room, mirrored
  }
  EXPECT_EQ(last, 0);
}

TEST(ReflectionFilter, ALidarThatIsNotAFullCircle)
{
  // Only the half ahead: the same leg, and nothing read outside the scan
  laser_filters::ReflectionDetector d(settings());
  int last = -1;
  for (int i = 0; i < 17; ++i) {
    const double x = 0.025 * i;
    LaserScan m = scan({at(0.9, 0.1, x)}, i * 0.1);
    m.ranges = std::vector<float>(m.ranges.begin() + N / 4, m.ranges.begin() + 3 * N / 4);
    m.intensities.assign(N / 2, 15.0);
    m.angle_min = -M_PI / 2;
    for (size_t k = 0; k < m.ranges.size(); ++k) {if (m.ranges[k] < 1.0) {m.intensities[k] = 3.0;}}
    const tf2::Transform p = pose(x);
    last = removed(d.detect(m, &p));
  }
  EXPECT_EQ(last, 0);
}

TEST(ReflectionFilter, ThePluginTakesThePoseFromTf)
{
  auto node = std::make_shared<rclcpp::Node>("chain", rclcpp::NodeOptions().parameter_overrides({
    {"params.max_intensity", 6.0}, {"params.fixed_frame", "odom"}}));
  laser_filters::LaserScanReflectionFilter filter;
  ASSERT_TRUE(filter.filters::FilterBase<LaserScan>::configure(
      "params", "reflections", node->get_node_logging_interface(), node->get_node_parameters_interface()));
  tf2_ros::TransformBroadcaster tf(*node);
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  LaserScan last;
  for (int i = 0; i < 17; ++i) {
    const LaserScan m = scan({at(0.9, 0.1, 0.025 * i)}, i * 0.1);
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = m.header.stamp;
    t.header.frame_id = "odom";
    t.child_frame_id = "laser";
    t.transform = tf2::toMsg(pose(0.025 * i));
    tf.sendTransform(t);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    ASSERT_TRUE(filter.update(m, last));
  }
  EXPECT_EQ(std::count_if(last.ranges.begin(), last.ranges.end(), [](float r) {return std::isnan(r);}), 0);
}

TEST(ReflectionFilter, ThePluginRemovesAReflectionWithNaN)
{
  auto node = std::make_shared<rclcpp::Node>("chain", rclcpp::NodeOptions().parameter_overrides({
    {"params.max_intensity", 6.0}}));
  laser_filters::LaserScanReflectionFilter filter;
  ASSERT_TRUE(filter.filters::FilterBase<LaserScan>::configure(
      "params", "reflections", node->get_node_logging_interface(), node->get_node_parameters_interface()));
  LaserScan out;
  ASSERT_TRUE(filter.update(scan({{400, 2, 0.41, 3}}), out));
  EXPECT_TRUE(std::isnan(out.ranges[400]) && std::isnan(out.ranges[401]));
  EXPECT_FLOAT_EQ(out.ranges[399], 3.0f);
  EXPECT_FLOAT_EQ(out.intensities[400], 3.0f);
}

TEST(ReflectionFilter, TheIntensityMustBeSet)
{
  auto node = std::make_shared<rclcpp::Node>("chain", rclcpp::NodeOptions());
  laser_filters::LaserScanReflectionFilter filter;
  EXPECT_FALSE(filter.filters::FilterBase<LaserScan>::configure(
      "params", "reflections", node->get_node_logging_interface(), node->get_node_parameters_interface()));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
