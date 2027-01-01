/*
 *  Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, NandoMadrid (ROS2D2)
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   1. Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *
 *   2. Redistributions in binary form must reproduce the above
 *      copyright notice, this list of conditions and the following
 *      disclaimer in the documentation and/or other materials provided
 *      with the distribution.
 *
 *   3. Neither the name of the copyright holder nor the names of its
 *      contributors may be used to endorse or promote products derived
 *      from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  reflection_filter.h
 */

#ifndef LASER_FILTERS__REFLECTION_FILTER_H_
#define LASER_FILTERS__REFLECTION_FILTER_H_

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <filters/filter_base.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace laser_filters
{

struct ReflectionSettings
{
  double max_range = 0.7;       // m: farther than this nothing is removed
  double max_intensity = 0.0;   // echoes above this are never removed (depends on the lidar)
  double max_width = 0.03;      // m: a weak thing narrower than this is a reflection
  double sure_width = 0.08;     // m: a weak thing at least this wide is always kept. In between, it is
                                // kept once it has been at the same place min_scans scans in a row
  int min_scans = 3;
  double memory = 5.0;          // s the scans seen from elsewhere are kept
  double min_motion = 0.10;     // m the lidar must have moved for a scan to be "from elsewhere"
};

/**
 * @brief Which rays of a scan are reflections and not things: near, weak AND narrow, all three.
 *
 * With the pose of the lidar in a fixed frame, a speck where earlier scans from elsewhere ended too is
 * kept: a thin dark chair leg stays where it is in the room, a reflection travels with the robot. That
 * rule only gives points back, it never removes one.
 */
class ReflectionDetector
{
public:
  explicit ReflectionDetector(const ReflectionSettings & settings = ReflectionSettings())
  : s_(settings) {}

  /// @param pose the lidar in the fixed frame, or nullptr when it is not known
  std::vector<bool> detect(const sensor_msgs::msg::LaserScan & scan, const tf2::Transform * pose = nullptr)
  {
    const double now = rclcpp::Time(scan.header.stamp).seconds();
    std::vector<bool> out = weakSpecks(now, scan);

    while (!looks_.empty() && !(now >= looks_.front().time && now - looks_.front().time <= s_.memory)) {
      looks_.pop_front();
    }
    if (pose) {
      if (std::find(out.begin(), out.end(), true) != out.end()) {
        giveBackWhatStayed(out, scan, *pose);
      }
      if (looks_.empty() || now - looks_.back().time >= LOOK_EVERY) {
        looks_.push_back({now, pose->getOrigin(), pose->inverse(), scan.ranges});
      }
    }
    return out;
  }

private:
  static constexpr double JOIN = 0.05;        // m between neighbouring rays of the same thing
  static constexpr double MOVE = 0.05;        // m a thing may move between two scans, seen from the lidar
  static constexpr double GAP = 0.35;         // s without scans: nothing to compare with
  static constexpr double LOOK_EVERY = 0.2;   // s between two of the scans kept
  static constexpr int LOOK_HITS = 2;         // scans from elsewhere that must have ended there
  static constexpr double LOOK_IN = 0.04;     // m: a ray this close to the distance of the speck ended at it
  static constexpr double LOOK_PAST = 0.10;   // m: a ray this much longer went past it

  struct Point { double x, y; };
  struct Seen { double time; std::vector<Point> points; };
  struct Look { double time; tf2::Vector3 origin; tf2::Transform to_lidar; std::vector<float> ranges; };

  static bool fullCircle(const sensor_msgs::msg::LaserScan & scan)
  {
    return (scan.ranges.size() + 1.5) * std::abs(scan.angle_increment) >= 2.0 * M_PI;
  }

  /// The scan alone, and the two before it.
  std::vector<bool> weakSpecks(double now, const sensor_msgs::msg::LaserScan & scan)
  {
    const auto & r = scan.ranges;
    const auto & q = scan.intensities;
    const size_t n = r.size();
    std::vector<bool> out(n, false);
    Seen doubtful{now, {}};

    if (!seen_.empty() && !(now >= seen_.back().time && now - seen_.back().time <= GAP)) {
      seen_.clear();
    }
    const bool compare = static_cast<int>(seen_.size()) >= s_.min_scans - 1;

    // Without intensities, or with all of them as weak, there is nothing to tell a reflection by
    const bool usable = n && q.size() == n &&
      std::any_of(q.begin(), q.end(), [this](float v) {return v > s_.max_intensity;});

    near_.clear();
    if (usable) {
      for (size_t i = 0; i < n; ++i) {
        if (std::isfinite(r[i]) && r[i] > 0.0 && r[i] < s_.max_range + JOIN) {near_.push_back(i);}
      }
    }
    if (!near_.empty()) {
      // The things: runs of near rays, first and one past the last in near_
      std::vector<std::pair<size_t, size_t>> things;
      size_t first = 0;
      for (size_t k = 1; k <= near_.size(); ++k) {
        if (k == near_.size() || near_[k] - near_[k - 1] > 2 ||
          std::abs(r[near_[k]] - r[near_[k - 1]]) > JOIN)
        {
          things.emplace_back(first, k);
          first = k;
        }
      }
      // One thing across the ends of a full circle
      if (things.size() > 1 && fullCircle(scan) && near_.front() + n - near_.back() <= 2 &&
        std::abs(r[near_.front()] - r[near_.back()]) <= JOIN)
      {
        things.front() = {things.back().first, near_.size() + things.front().second};
        things.pop_back();
      }
      for (const auto & t : things) {
        double distance = std::numeric_limits<double>::max(), strongest = 0.0;
        for (size_t k = t.first; k < t.second; ++k) {
          const size_t i = near_[k % near_.size()];
          distance = std::min<double>(distance, r[i]);
          strongest = std::max<double>(strongest, q[i]);
        }
        if (distance >= s_.max_range || strongest > s_.max_intensity) {continue;}
        const size_t a = near_[t.first], b = near_[(t.second - 1) % near_.size()];
        const double width = ((b + n - a) % n + 1) * std::abs(scan.angle_increment) * distance;
        if (width >= s_.sure_width) {continue;}
        bool reflection = width < s_.max_width;
        if (!reflection) {
          const size_t m = near_[(t.first + (t.second - t.first) / 2) % near_.size()];
          const Point p{r[m] * std::cos(m * scan.angle_increment), r[m] * std::sin(m * scan.angle_increment)};
          doubtful.points.push_back(p);
          reflection = compare && !stayed(p);
        }
        if (reflection) {
          for (size_t k = t.first; k < t.second; ++k) {out[near_[k % near_.size()]] = true;}
        }
      }
    }
    seen_.push_back(std::move(doubtful));
    while (static_cast<int>(seen_.size()) > s_.min_scans - 1) {seen_.pop_front();}
    return out;
  }

  /// Was it near p in every one of the scans before? The older the scan, the farther it may be.
  bool stayed(const Point & p) const
  {
    int age = 1;
    for (auto s = seen_.rbegin(); s != seen_.rend(); ++s, ++age) {
      if (std::none_of(s->points.begin(), s->points.end(), [&](const Point & o) {
          return std::hypot(p.x - o.x, p.y - o.y) <= MOVE * age;
        }))
      {
        return false;
      }
    }
    return true;
  }

  /// Takes out of `out` the specks where the scans from elsewhere ended too.
  void giveBackWhatStayed(
    std::vector<bool> & out, const sensor_msgs::msg::LaserScan & scan, const tf2::Transform & pose) const
  {
    std::vector<const Look *> elsewhere;
    for (const auto & k : looks_) {
      if (k.ranges.size() == out.size() && (k.origin - pose.getOrigin()).length() >= s_.min_motion) {
        elsewhere.push_back(&k);
      }
    }
    if (elsewhere.size() < static_cast<size_t>(LOOK_HITS)) {return;}

    std::vector<size_t> speck;
    auto check = [&]() {
        const size_t m = speck[speck.size() / 2];
        const double a = scan.angle_min + m * scan.angle_increment;
        const tf2::Vector3 place = pose * tf2::Vector3(scan.ranges[m] * std::cos(a), scan.ranges[m] * std::sin(a), 0.0);
        int ended = 0, past = 0;
        for (const Look * k : elsewhere) {
          const int v = verdict(*k, scan, place);
          ended += v > 0;
          past += v < 0;
        }
        if (ended >= LOOK_HITS && ended >= 2 * past) {
          for (size_t i : speck) {out[i] = false;}
        }
      };
    for (size_t i = 0; i < out.size(); ++i) {
      if (!out[i]) {continue;}
      if (!speck.empty() && i - speck.back() > 2) {
        check();
        speck.clear();
      }
      speck.push_back(i);
    }
    if (!speck.empty()) {check();}
  }

  /// 1: the rays of that scan ended at the place. -1: they went past it. 0: it cannot tell.
  static int verdict(const Look & look, const sensor_msgs::msg::LaserScan & scan, const tf2::Vector3 & place)
  {
    const long n = static_cast<long>(look.ranges.size());
    const tf2::Vector3 p = look.to_lidar * place;
    const double distance = std::hypot(p.x(), p.y());
    double turn = (std::atan2(p.y(), p.x()) - scan.angle_min) / scan.angle_increment;
    const bool circle = fullCircle(scan);
    if (!circle) {                                    // the angle, counted from the first ray
      const double whole = 2.0 * M_PI / std::abs(scan.angle_increment);
      turn = std::fmod(std::fmod(turn, whole) + whole, whole);
      if (turn > whole - 1.0) {turn -= whole;}
    }
    const long ray = std::lrint(turn);
    bool ended = false, past = true;
    for (long k = ray - 1; k <= ray + 1; ++k) {
      if (!circle && (k < 0 || k >= n)) {return 0;}
      const double there = look.ranges[((k % n) + n) % n];
      if (!std::isfinite(there)) {
        past = false;
        continue;
      }
      ended = ended || std::abs(there - distance) <= LOOK_IN;
      past = past && there > distance + LOOK_PAST;
    }
    return ended ? 1 : (past ? -1 : 0);
  }

  ReflectionSettings s_;
  std::vector<size_t> near_;
  std::deque<Seen> seen_;       // the doubtful things of the scans before, the newest last
  std::deque<Look> looks_;      // the scans kept with their pose, the newest last
};

/**
 * @brief Removes the reflections near the lidar: points that are near, weak and narrow, all three.
 */
class LaserScanReflectionFilter : public filters::FilterBase<sensor_msgs::msg::LaserScan>
{
public:
  bool configure() override
  {
    ReflectionSettings s;
    getParam("max_intensity", s.max_intensity, true, -1.0);
    getParam("max_range", s.max_range, true, s.max_range);
    getParam("max_width", s.max_width, true, s.max_width);
    getParam("sure_width", s.sure_width, true, s.sure_width);
    getParam("min_scans", s.min_scans, true, s.min_scans);
    getParam("memory", s.memory, true, s.memory);
    getParam("min_motion", s.min_motion, true, s.min_motion);
    getParam("fixed_frame", fixed_frame_, true, std::string());
    if (s.max_intensity < 0.0) {
      RCLCPP_ERROR(logging_interface_->get_logger(),
        "LaserScanReflectionFilter: max_intensity is not set. It depends on the lidar: look at the "
        "intensities of the reflections and of real things at the same distance.");
      return false;
    }
    if (s.sure_width < s.max_width || s.min_scans < 1) {
      RCLCPP_ERROR(logging_interface_->get_logger(),
        "LaserScanReflectionFilter: sure_width must be at least max_width, and min_scans at least 1.");
      return false;
    }
    detector_ = ReflectionDetector(s);
    if (!fixed_frame_.empty()) {
      // Its own node name, also when the launch file renames the node of the chain
      node_ = std::make_shared<rclcpp::Node>("laser_scan_reflection_filter", rclcpp::NodeOptions().arguments(
        {"--ros-args", "-r", "__node:=laser_scan_reflection_filter"}).start_parameter_services(false)
        .start_parameter_event_publisher(false));
      buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
      listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, *node_);
    }
    return true;
  }

  bool update(const sensor_msgs::msg::LaserScan & input_scan, sensor_msgs::msg::LaserScan & filtered_scan) override
  {
    tf2::Transform pose;
    const bool known = lidarPose(input_scan, pose);
    const std::vector<bool> reflections = detector_.detect(input_scan, known ? &pose : nullptr);
    filtered_scan = input_scan;
    for (size_t i = 0; i < reflections.size(); ++i) {
      if (reflections[i]) {filtered_scan.ranges[i] = std::numeric_limits<float>::quiet_NaN();}
    }
    return true;
  }

private:
  static constexpr double POSE_AGE = 0.2;     // s: the last pose is good enough if it is this close to the scan

  /// The lidar in the fixed frame. It never waits: without a pose the filter works with the scan alone.
  bool lidarPose(const sensor_msgs::msg::LaserScan & scan, tf2::Transform & pose)
  {
    if (!buffer_) {return false;}
    const rclcpp::Time stamp(scan.header.stamp);
    try {
      geometry_msgs::msg::TransformStamped t;
      try {
        t = buffer_->lookupTransform(fixed_frame_, scan.header.frame_id, tf2_ros::fromMsg(scan.header.stamp));
      } catch (const tf2::ExtrapolationException &) {
        t = buffer_->lookupTransform(fixed_frame_, scan.header.frame_id, tf2::TimePointZero);
        if (std::abs((stamp - rclcpp::Time(t.header.stamp)).seconds()) > POSE_AGE) {return false;}
      }
      tf2::fromMsg(t.transform, pose);
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
        "No pose of %s in %s, filtering with the scan alone: %s",
        scan.header.frame_id.c_str(), fixed_frame_.c_str(), e.what());
      return false;
    }
  }

  std::string fixed_frame_;
  ReflectionDetector detector_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
};

}  // namespace laser_filters

#endif  // LASER_FILTERS__REFLECTION_FILTER_H_
