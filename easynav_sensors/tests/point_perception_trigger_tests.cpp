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
/// \brief PointPerception sets new_data only when the visible perception changes: looking
/// again (integrate_pending_perceptions()) must not trigger the RT cycle again (#162).

#include <chrono>
#include <cstdint>
#include <string>
#include <utility>

#include "gtest/gtest.h"

#include "crom/sensor_msgs/msg/laser_scan.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_common/testing/Initialize.hpp"

using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using namespace std::chrono_literals;

namespace
{

// Stamps a few hundred milliseconds apart: further than a lookup goes ahead of the last
// transform, and nearer than what is taken for a clock that went back.
crom::Time t(int step) {return crom::Time() + 100s + step * 400ms;}

pcl::PointCloud<pcl::PointXYZ> cloud(std::size_t n)
{
  pcl::PointCloud<pcl::PointXYZ> c;
  c.points.resize(n, pcl::PointXYZ(1.0f, 0.0f, 0.0f));
  c.width = static_cast<std::uint32_t>(n);
  c.height = 1;
  return c;
}

}  // namespace

class PointPerceptionTriggerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    // Where this frame is holds at any time.
    ASSERT_TRUE(tf_.set_static("base_link", "laser_static", identity()));
  }

  static crom::Transform identity() {return crom::Transform::from_translation(0.0, 0.0, 0.0);}

  // base_link -> `frame` at `stamp`.
  void set_tf(const std::string & frame, crom::Time stamp)
  {
    ASSERT_TRUE(tf_.set("base_link", frame, stamp, identity()));
  }

  // What the handler does with each message in its cycle.
  void receive(
    easynav::PointPerception & p, const std::string & frame, int step, std::size_t n = 3)
  {
    p.set_pending_cloud(cloud(n), std::string(frame), t(step));
    p.integrate_pending_perceptions(tf_);
  }

  easynav::testing::Domain domain_;
  crom::Component component_ {"trigger_test", "/", Parameters().arguments()};
  crom::Tf tf_ {component_.tf()};
};

TEST_F(PointPerceptionTriggerTest, EmptyPerceptionNeverTriggers)
{
  easynav::PointPerception p;
  for (int i = 0; i < 3; ++i) {
    p.integrate_pending_perceptions(tf_);
    EXPECT_FALSE(p.consume_new_data());
  }
  EXPECT_FALSE(p.valid);
  EXPECT_TRUE(p.data.empty());
}

TEST_F(PointPerceptionTriggerTest, NewMessageTriggersOnceAndReadsDoNotRearm)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1, 5);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_FALSE(p.consume_new_data()) << "consume clears it";

  for (int i = 0; i < 50; ++i) {
    p.integrate_pending_perceptions(tf_);
    ASSERT_FALSE(p.consume_new_data()) << "read #" << i << " re-armed new_data";
  }
  EXPECT_TRUE(p.valid);
  EXPECT_EQ(p.stamp, t(1));
  EXPECT_EQ(p.frame_id, "laser_static");
  EXPECT_EQ(p.data.size(), 5u);
}

TEST_F(PointPerceptionTriggerTest, NewDataStaysSetUntilConsumed)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  p.integrate_pending_perceptions(tf_);
  p.integrate_pending_perceptions(tf_);
  EXPECT_TRUE(p.new_data);
  EXPECT_TRUE(p.consume_new_data()) << "reads must not clear an unconsumed message";
  EXPECT_FALSE(p.consume_new_data());
  // The same without any transform for its frame.
  easynav::PointPerception q;
  receive(q, "laser_no_tf", 1);
  for (int i = 0; i < 5; ++i) {
    q.integrate_pending_perceptions(tf_);
  }
  EXPECT_TRUE(q.consume_new_data());
  EXPECT_FALSE(q.consume_new_data());
}

TEST_F(PointPerceptionTriggerTest, EachMessageTriggersOnceWithReadsInBetween)
{
  easynav::PointPerception p;
  for (int step = 1; step <= 10; ++step) {
    receive(p, "laser_static", step, static_cast<std::size_t>(step));
    int triggers = 0;
    for (int cycle = 0; cycle < 5; ++cycle) {  // RT cycles: read, then consume
      p.integrate_pending_perceptions(tf_);
      triggers += p.consume_new_data() ? 1 : 0;
    }
    EXPECT_EQ(triggers, 1) << "message " << step;
    EXPECT_EQ(p.stamp, t(step));
    EXPECT_EQ(p.data.size(), static_cast<std::size_t>(step));
  }
}

TEST_F(PointPerceptionTriggerTest, MessagesBetweenCyclesTriggerOnce)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  receive(p, "laser_static", 2);
  receive(p, "laser_static", 3);
  EXPECT_TRUE(p.consume_new_data());
  p.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.stamp, t(3));
}

TEST_F(PointPerceptionTriggerTest, PendingMessageIntegratedByReadTriggers)
{
  // The message is only stored; the first read integrates it.
  easynav::PointPerception p;
  p.set_pending_cloud(cloud(4), "laser_static", t(1));
  EXPECT_FALSE(p.consume_new_data());
  p.integrate_pending_perceptions(tf_);
  EXPECT_TRUE(p.consume_new_data());
  p.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.data.size(), 4u);
}

TEST_F(PointPerceptionTriggerTest, LateTfTriggersWhenTheNewerScanBecomesVisible)
{
  set_tf("laser_late", t(10));
  easynav::PointPerception p;
  receive(p, "laser_late", 10, 2);
  EXPECT_TRUE(p.consume_new_data());

  // Newer scan without TF yet: the visible one does not change, so no trigger.
  receive(p, "laser_late", 11, 7);
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.stamp, t(10));
  EXPECT_EQ(p.data.size(), 2u);
  for (int i = 0; i < 5; ++i) {
    p.integrate_pending_perceptions(tf_);
    EXPECT_FALSE(p.consume_new_data());
  }

  // Its TF arrives: the next read shows it and triggers once.
  set_tf("laser_late", t(11));
  p.integrate_pending_perceptions(tf_);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.stamp, t(11));
  EXPECT_EQ(p.data.size(), 7u);
  p.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(p.consume_new_data());
}

TEST_F(PointPerceptionTriggerTest, WithoutTfEachNewerScanTriggers)
{
  easynav::PointPerception p;
  receive(p, "laser_no_tf", 1);
  EXPECT_TRUE(p.consume_new_data());
  p.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(p.consume_new_data());

  receive(p, "laser_no_tf", 2);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.stamp, t(2));
  for (int i = 0; i < 5; ++i) {
    p.integrate_pending_perceptions(tf_);
    EXPECT_FALSE(p.consume_new_data());
  }
}

TEST_F(PointPerceptionTriggerTest, OlderOutOfOrderScanDoesNotTrigger)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 5, 5);
  EXPECT_TRUE(p.consume_new_data());

  receive(p, "laser_static", 3, 3);
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.stamp, t(5));
  EXPECT_EQ(p.data.size(), 5u);
  // Nor later, nor without a transform for its frame.
  p.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(p.consume_new_data());
  easynav::PointPerception q;
  receive(q, "laser_no_tf", 5, 5);
  EXPECT_TRUE(q.consume_new_data());
  receive(q, "laser_no_tf", 4, 3);
  EXPECT_FALSE(q.consume_new_data());
  EXPECT_EQ(q.stamp, t(5));
  EXPECT_EQ(q.data.size(), 5u);
  // The next newer one triggers as always.
  receive(p, "laser_static", 6, 6);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.data.size(), 6u);
}

TEST_F(PointPerceptionTriggerTest, StaleDataIsNotRevivedByReads)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  EXPECT_TRUE(p.consume_new_data());

  p.valid = false;  // what SensorsNode does when the data expires
  for (int i = 0; i < 5; ++i) {
    p.integrate_pending_perceptions(tf_);
    EXPECT_FALSE(p.consume_new_data());
    EXPECT_FALSE(p.valid);
  }

  receive(p, "laser_static", 2);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_TRUE(p.valid);
}

TEST_F(PointPerceptionTriggerTest, ScanFromAnotherFrameWithSameStampTriggers)
{
  easynav::PointPerception p;
  receive(p, "laser_no_tf_a", 1);
  EXPECT_TRUE(p.consume_new_data());
  receive(p, "laser_no_tf_b", 1, 4);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.frame_id, "laser_no_tf_b");
  EXPECT_EQ(p.data.size(), 4u);
  p.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(p.consume_new_data()) << "once";
}

TEST_F(PointPerceptionTriggerTest, ResentScanWithSameStampTriggers)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1, 2);
  EXPECT_TRUE(p.consume_new_data());
  receive(p, "laser_static", 1, 6);  // e.g. a coarse sim clock
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.data.size(), 6u);
  EXPECT_EQ(p.stamp, t(1));
  p.integrate_pending_perceptions(tf_);
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.data.size(), 6u);
}

// As the official HandlerTriggersOncePerScanWhilePluginsFuse, without its fuse(): here a
// view never integrates what a handler keeps, so only the cycles of the handler count.
TEST_F(PointPerceptionTriggerTest, HandlerTriggersOncePerScan)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("scan.topic", "trigger_scan").set("scan.type", "sensor_msgs/msg/LaserScan")
    .arguments());
  easynav::PointPerceptionHandler handler;
  easynav::testing::initialize(handler, node, "scan");
  auto scans = component_.connect_out<crom::sensor_msgs::msg::LaserScan>("trigger_scan");
  const auto cycle = [&] {
      bool triggered = false;
      in_rt_cycles(node, [&](crom::Cycle & c) {triggered = handler.cycle_rt(c);});
      return triggered;
    };
  EXPECT_FALSE(cycle()) << "no data yet";

  const crom::Time t0 = component_.now();
  for (int i = 1; i <= 3; ++i) {
    crom::sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "laser_no_tf";
    scan.header.stamp = easynav::to_stamp(t0 + std::chrono::milliseconds(i));
    scan.angle_min = -0.5f;
    scan.angle_increment = 0.5f;
    scan.range_min = 0.1f;
    scan.range_max = 10.0f;
    scan.ranges = {1.0f, 2.0f, 3.0f};
    scans.set(scan);
    int triggers = 0;
    for (int c = 0; c < 20; ++c) {
      triggers += cycle() ? 1 : 0;
    }
    EXPECT_EQ(triggers, 1) << "scan " << i;
  }
}

TEST_F(PointPerceptionTriggerTest, CopyKeepsNewData)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  easynav::PointPerception copy(p);
  EXPECT_TRUE(copy.consume_new_data());
  EXPECT_TRUE(p.consume_new_data()) << "consuming the copy leaves the original";
}
