// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
/// \file
/// \brief The sensors node and the view of the points allocate nothing in a real-time cycle once
/// warm, grow once when a larger cloud comes, and give what they gave when they did allocate.

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/sensor_msgs/msg/laser_scan.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Allocations.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_core/Transitions.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using easynav::PointPerception;
using easynav::PointPerceptions;
using easynav::PointPerceptionsOpsView;
using easynav::testing::allocations_of;
using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using namespace std::chrono_literals;

namespace
{

// Longer than what a string keeps inside itself, as those of a robot with a prefix.
const std::string kRobot {"robot_one/base_footprint"};  // NOLINT(runtime/string)
const std::string kLaser {"robot_one/laser_front_link"};  // NOLINT(runtime/string)
const std::string kCamera {"robot_one/camera_optical_frame"};  // NOLINT(runtime/string)
const std::string kOdom {"robot_one/odom"};  // NOLINT(runtime/string)
// When the clouds were taken, and when they are used: the robot moved meanwhile.
const crom::Time kTaken = crom::Time() + 10s;
const crom::Time kUsed = kTaken + 200ms;

Cloud random_cloud(std::mt19937 & random, std::size_t points)
{
  std::uniform_real_distribution<float> at(-4.0f, 4.0f);
  Cloud cloud;
  for (std::size_t i = 0; i < points; ++i) {
    if (i % 17 == 5) {
      const float nan = std::numeric_limits<float>::quiet_NaN();  // A ray that saw nothing
      cloud.push_back(pcl::PointXYZ(nan, nan, nan));
    } else {
      cloud.push_back(pcl::PointXYZ(at(random), at(random), at(random)));
    }
  }
  return cloud;
}

std::shared_ptr<PointPerception> perception(const std::string & frame, const Cloud & cloud)
{
  auto made = std::make_shared<PointPerception>();
  made->frame_id = frame;
  made->stamp = kTaken;
  made->valid = true;
  made->data = cloud;
  return made;
}

void expect_same(const Cloud & a, const Cloud & b)
{
  ASSERT_EQ(a.size(), b.size());
  EXPECT_EQ(a.width, b.width);
  EXPECT_EQ(a.height, b.height);
  EXPECT_EQ(a.is_dense, b.is_dense);
  EXPECT_EQ(a.header.frame_id, b.header.frame_id);
  for (std::size_t i = 0; i < a.size(); ++i) {
    // Bit by bit, and what is not a number is so in both.
    for (int k = 0; k < 3; ++k) {
      const float x = a[i].data[k], y = b[i].data[k];
      ASSERT_TRUE(x == y || (std::isnan(x) && std::isnan(y))) << "point " << i;
    }
  }
}

}  // namespace

class SensorsRtAllocationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = kRobot;
    easynav::set_tf_info(frames);
    ASSERT_TRUE(tf_.set_static(kRobot, kLaser, crom::Transform::from_translation(0.1, 0.0, 0.3)));
    ASSERT_TRUE(tf_.set_static(kRobot, kCamera, crom::Transform::from_translation(0.0, 0.2, 1.0)));
    // It advances and turns, 50 Hz, from a while before the clouds to a while after.
    for (int i = -10; i <= 20; ++i) {
      ASSERT_TRUE(
        tf_.set(
          kOdom, kRobot, kTaken + i * 20ms, crom::Transform::from_xy_yaw(0.01 * i, 0.0, 0.02 * i)));
    }
  }

  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // What the reflex, the MPC and the filters do between them.
  void look(
    PointPerceptionsOpsView & view, const std::vector<double> & min,
    const std::vector<double> & max)
  {
    view.downsample(0.1).fuse_at(tf_, kRobot, kUsed, kOdom).filter(min, max, false)
    .fuse(tf_, kCamera).downsample(0.2).filter(min, max);
  }

  easynav::testing::Domain domain_;
  crom::Component component_ {"view_test", "/", Parameters().arguments()};
  crom::Tf tf_ {component_.tf()};
  std::mt19937 random_ {3};
};

TEST_F(SensorsRtAllocationTest, TheCounterSeesTheMemoryOfAPointCloud)
{
  EXPECT_GE(allocations_of([] {Cloud cloud; cloud.resize(10);}), 1u);
}

TEST_F(SensorsRtAllocationTest, AKeptViewAllocatesNothingOnceWarmAndGrowsOnce)
{
  const std::vector<double> min {-3.0, -3.0, -1.0}, max {3.0, 3.0, 2.0};
  PointPerceptions small {
    perception(kLaser, random_cloud(random_, 300)),
    perception(kCamera, random_cloud(random_, 200))};
  PointPerceptions large {
    perception(kLaser, random_cloud(random_, 5000)), small[1],
    perception(kRobot, random_cloud(random_, 700))};
  PointPerceptionsOpsView view;
  Cloud out;
  // Looks at them in turns: what it allocates.
  auto looking = [&](const std::vector<const PointPerceptions *> & turns, int times) {
      return allocations_of(
        [&] {
          for (int i = 0; i < times; ++i) {
            look(view.look_at(*turns[i % turns.size()]), min, max);
            view.as_points(out);
            ASSERT_FALSE(out.empty());
          }
        });
    };
  EXPECT_GT(looking({&small}, 1), 0u) << "the first time it makes its memory";
  EXPECT_EQ(looking({&small}, 100), 0u);
  EXPECT_GT(looking({&large}, 1), 0u) << "more points, and one sensor more";
  EXPECT_EQ(looking({&small, &large, &large}, 100), 0u)
    << "it grew once, and keeps it when there are fewer";
}

TEST_F(SensorsRtAllocationTest, LeavingOutWhatCannotBePlacedAllocatesNothingOnceWarm)
{
  // One sensor whose frame nobody told of, another from before the odometry started.
  auto too_old = perception(kLaser, random_cloud(random_, 300));
  too_old->stamp = kTaken - 5s;
  const PointPerceptions perceptions {
    perception(kLaser, random_cloud(random_, 300)),
    perception("robot_one/a_frame_nobody_told_of", random_cloud(random_, 200)), too_old};
  PointPerceptionsOpsView view;
  Cloud out;
  auto looking = [&](int times) {
      return allocations_of(
        [&] {
          for (int i = 0; i < times; ++i) {
            view.look_at(perceptions).fuse_at(tf_, kRobot, kUsed, kOdom).as_points(out);
            ASSERT_FALSE(view.all_placed());
            ASSERT_EQ(out.size(), 300u);
            view.look_at(perceptions).fuse(tf_, kOdom).as_points(out);
            ASSERT_FALSE(view.all_placed());
            ASSERT_EQ(out.size(), 300u);
          }
        });
    };
  looking(3);
  EXPECT_EQ(looking(100), 0u);
}

TEST_F(SensorsRtAllocationTest, AKeptViewGivesWhatANewOneDoes)
{
  // Whatever it looked at before, and whatever was asked of it then.
  std::uniform_int_distribution<int> some(0, 3);
  std::uniform_real_distribution<double> bound(0.5, 4.0);
  const std::string frames[] = {kRobot, kLaser, kCamera, "unknown"};
  const double nan = std::nan("");
  PointPerceptionsOpsView kept;
  Cloud out;
  for (int round = 0; round < 500; ++round) {
    PointPerceptions perceptions;
    for (int i = some(random_); i > 0; --i) {
      perceptions.push_back(
        perception(frames[some(random_)], random_cloud(random_, 40 * some(random_))));
      const_cast<PointPerception &>(*perceptions.back()).valid = some(random_) > 0;
    }
    if (some(random_) == 0) {perceptions.push_back(nullptr);}
    const std::vector<double> min {-bound(random_), some(random_) ? -bound(random_) : nan};
    const std::vector<double> max {bound(random_), bound(random_), bound(random_)};
    const double leaf = 0.1 * bound(random_);
    const int first = some(random_), second = some(random_);
    auto ask = [&](PointPerceptionsOpsView & view) {
        for (const int what : {first, second}) {
          switch (what) {
            case 0: view.downsample(leaf); break;
            case 1: view.fuse(tf_, kRobot).filter(min, max); break;
            case 2: view.filter(min, max, false).collapse({nan, nan, 0.0}); break;
            default: look(view, min, max);
          }
        }
      };
    PointPerceptionsOpsView fresh(perceptions);
    ask(fresh);
    ask(kept.look_at(perceptions));
    kept.as_points(out);
    expect_same(out, fresh.as_points());
    EXPECT_EQ(kept.get_latest_stamp(), fresh.get_latest_stamp());
    EXPECT_EQ(&kept.get_perceptions(), &perceptions) << "not a copy";
  }
}

TEST_F(SensorsRtAllocationTest, AViewOfNothingGivesNothing)
{
  PointPerceptionsOpsView view;
  Cloud out = random_cloud(random_, 5);
  view.downsample(0.1).fuse(tf_, kRobot).as_points(out);
  EXPECT_TRUE(out.empty()) << "what the cloud had is not kept";
  EXPECT_EQ(view.get_perceptions().size(), 0u);
}

TEST_F(SensorsRtAllocationTest, AViewThatOwnedItsPointsLooksAtOthers)
{
  PointPerceptionsOpsView view(*perception(kLaser, random_cloud(random_, 50)));
  view.add(random_cloud(random_, 10), kRobot, crom::Time() + 20s);
  view.collapse({0.0}, false);
  const PointPerceptions others {perception(kRobot, random_cloud(random_, 16))};
  EXPECT_EQ(view.look_at(others).as_points().size(), 16u);
  expect_same(view.as_points(), PointPerceptionsOpsView(others).as_points());
}

TEST_F(SensorsRtAllocationTest, AMovedViewLooksAtItsOwnPoints)
{
  const Cloud cloud = random_cloud(random_, 20);
  auto made = std::make_unique<PointPerceptionsOpsView>(*perception(kLaser, cloud));
  PointPerceptionsOpsView moved(std::move(*made));
  made.reset();
  EXPECT_EQ(moved.get_perceptions().size(), 1u);
  EXPECT_EQ(moved.downsample(0.01).as_points().empty(), false);
}

TEST_F(SensorsRtAllocationTest, AFieldOfPointsAsAMessageKeepsItsMemory)
{
  const Cloud large = random_cloud(random_, 100), small = random_cloud(random_, 7);
  crom::sensor_msgs::msg::PointCloud2 msg;
  easynav::points_to_rosmsg(large, msg);
  EXPECT_EQ(allocations_of([&] {easynav::points_to_rosmsg(small, msg);}), 0u);
  Cloud back;
  easynav::convert(msg, back);
  ASSERT_EQ(back.size(), 7u);
  const auto fresh = easynav::points_to_rosmsg(small);
  EXPECT_EQ(msg.data, fresh.data);
  EXPECT_EQ(msg.width, fresh.width);
  EXPECT_EQ(msg.row_step, fresh.row_step);
  ASSERT_EQ(msg.fields.size(), 3u);
  EXPECT_EQ(msg.fields[2].name, "z");
  EXPECT_EQ(msg.fields[2].offset, 8u);
}

TEST_F(SensorsRtAllocationTest, CloudsThatWaitForTheirTransformAllocateNothingOnceWarm)
{
  // A new cloud in every cycle, and their transform never comes: the ten newest wait.
  PointPerception waiting;
  Cloud cloud = random_cloud(random_, 500);
  std::string frame;
  int step = 0;
  auto cycles = [&](int count, int fewer) {
      for (int i = 0; i < count; ++i) {
        cloud.resize(500 - i % fewer);
        frame = "robot_one/a_frame_nobody_told_of";
        waiting.set_pending_cloud(
          std::move(cloud), std::move(frame), crom::Time() + 100s + ++step * 10ms);
        waiting.integrate_pending_perceptions(tf_);
        ASSERT_TRUE(waiting.consume_new_data()) << "without any transform, the newest is shown";
        // Again, without a new one.
        waiting.integrate_pending_perceptions(tf_);
        ASSERT_FALSE(waiting.consume_new_data());
      }
    };
  cycles(30, 1);
  EXPECT_EQ(allocations_of([&] {cycles(300, 100);}), 0u);
  EXPECT_EQ(waiting.data.size(), 401u);
}

TEST_F(SensorsRtAllocationTest, OfMoreCloudsThanItKeepsTheOldestIsForgotten)
{
  // Twelve wait and only ten are kept; the transform of the oldest frames comes later.
  PointPerception waiting;
  for (int i = 1; i <= 12; ++i) {
    waiting.set_pending_cloud(
      random_cloud(random_, i), "frame_" + std::to_string(i), crom::Time() + 100s + i * 1s);
    waiting.integrate_pending_perceptions(tf_);
  }
  waiting.consume_new_data();
  EXPECT_EQ(waiting.data.size(), 12u);
  const auto here = crom::Transform::from_translation(0.0, 0.0, 0.0);
  ASSERT_TRUE(tf_.set_static(kRobot, "frame_2", here));
  waiting.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(waiting.consume_new_data()) << "it was forgotten";
  ASSERT_TRUE(tf_.set_static(kRobot, "frame_3", here));
  waiting.integrate_pending_perceptions(tf_);
  EXPECT_TRUE(waiting.consume_new_data());
  EXPECT_EQ(waiting.data.size(), 3u) << "the oldest kept, with its own points";
  ASSERT_TRUE(tf_.set_static(kRobot, "frame_9", here));
  waiting.integrate_pending_perceptions(tf_);
  EXPECT_TRUE(waiting.consume_new_data());
  EXPECT_EQ(waiting.data.size(), 9u);
  EXPECT_EQ(waiting.frame_id, "frame_9");
}

// ─── The node, with its messages ─────────────────────────────────────────────────────────────

class SensorsNodeRtAllocationTest : public SensorsRtAllocationTest
{
protected:
  static Parameters parameters()
  {
    return Parameters().set("sensors", std::vector<std::string>{"laser", "camera"})
           .set("forget_time", 1000.0)
           .set("laser.topic", "scan").set("laser.type", "sensor_msgs/msg/LaserScan")
           .set("camera.topic", "cloud").set("camera.type", "sensor_msgs/msg/PointCloud2")
           .set("camera.group", "a_group_with_a_long_name");
  }

  // A real-time cycle of the node with a new message of each sensor; what it allocates.
  std::size_t cycle(std::size_t rays, std::size_t points)
  {
    crom::sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = kLaser;
    scan.header.stamp = easynav::to_stamp(node_->now());
    scan.angle_increment = 0.01f;
    scan.range_max = 10.0f;
    scan.ranges.assign(rays, 1.0f);
    scan_.set(scan);
    auto cloud = easynav::points_to_rosmsg(random_cloud(random_, points));
    cloud.header.frame_id = kCamera;
    cloud.header.stamp = scan.header.stamp;
    cloud_.set(cloud);
    std::size_t allocated = 0;
    bool news = false;
    in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {
        allocated = allocations_of([&] {news = node_->cycle_rt(cycle);});
      });
    EXPECT_TRUE(news);
    reader_.begin_cycle();
    EXPECT_EQ(reader_.get<PointPerception>("laser").data.size(), rays);
    EXPECT_EQ(reader_.get<PointPerception>("camera").data.size(), points);
    return allocated;
  }

  void make(crom::Transition transition)
  {
    ASSERT_TRUE(easynav::make_transition(*node_, transition));
  }

  std::unique_ptr<easynav::SensorsNode> node_ {
    std::make_unique<easynav::SensorsNode>(parameters().arguments())};
  crom::Component robot_ {"robot", "/", Parameters().arguments()};
  crom::Out<crom::sensor_msgs::msg::LaserScan> scan_ {
    robot_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan")};
  crom::Out<crom::sensor_msgs::msg::PointCloud2> cloud_ {
    robot_.connect_out<crom::sensor_msgs::msg::PointCloud2>("cloud")};
  easynav::NavState reader_ {node_->nav_state().main().view("reader")};
};

TEST_F(SensorsNodeRtAllocationTest, NewMessagesAllocateNothingOnceWarm)
{
  make(crom::Transition::Configure);
  for (int i = 0; i < 40; ++i) {
    cycle(360, 800);
                                                }
  for (int i = 0; i < 100; ++i) {
    ASSERT_EQ(cycle(360 - i, 800 - i), 0u) << "cycle " << i;
  }
}

TEST_F(SensorsNodeRtAllocationTest, ALargerCloudMakesItGrowOnlyOnce)
{
  make(crom::Transition::Configure);
  for (int i = 0; i < 40; ++i) {
    cycle(100, 100);
                                                }
  // Each buffer (of the messages, of the sensor, of the navigation state) grows once.
  std::size_t growing = 0;
  for (int i = 0; i < 40; ++i) {
    growing += cycle(1000, 5000) > 0 ? 1 : 0;
                                                                         }
  EXPECT_GT(growing, 0u);
  for (int i = 0; i < 60; ++i) {
    ASSERT_EQ(cycle(i % 2 ? 1000 : 100, i % 3 ? 5000 : 100), 0u) << "cycle " << i;
  }
}

TEST_F(SensorsNodeRtAllocationTest, ConfiguredAgainItWarmsUpAgain)
{
  make(crom::Transition::Configure);
  for (int i = 0; i < 40; ++i) {
    cycle(360, 800);
                                                }
  make(crom::Transition::Deactivate);
  make(crom::Transition::Cleanup);
  make(crom::Transition::Configure);
  for (int i = 0; i < 40; ++i) {
    cycle(360, 800);
                                                }
  for (int i = 0; i < 60; ++i) {
    ASSERT_EQ(cycle(360, 800), 0u) << "cycle " << i;
  }
}
