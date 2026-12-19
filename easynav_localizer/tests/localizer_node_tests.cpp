// Copyright 2025 Intelligent Robotics Lab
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

#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_localizer/LocalizerNode.hpp"

using easynav::LocalizerNode;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = crom::State;

class LocalizerNodeTest : public ::testing::Test
{
protected:
  // The parameters of a node with one plugin, the dummy one unless another class is said.
  static Parameters with_plugin(const std::string & plugin = "easynav_localizer/DummyLocalizer")
  {
    return Parameters().set("localizer_types", std::vector<std::string>{"mine"})
           .set("mine.plugin", plugin);
  }

  easynav::testing::Domain domain_;
};

TEST_F(LocalizerNodeTest, ItIsTheComponentOfItsName)
{
  LocalizerNode node(Parameters().arguments());
  EXPECT_EQ(node.name(), "localizer_node");
  EXPECT_EQ(node.state(), State::Unconfigured);
}

TEST_F(LocalizerNodeTest, WithoutPluginsItConfiguresAndDoesNothing)
{
  LocalizerNode node(Parameters().arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto pose = controller.connect_in<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      node.cycle_rt(cycle);
      node.cycle(cycle);
    }, 3);
  EXPECT_EQ(pose.get(), nullptr) << "no pose";
}

TEST_F(LocalizerNodeTest, ThePluginIsLoadedWhenItIsConfigured)
{
  LocalizerNode node(with_plugin().arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Inactive);
}

TEST_F(LocalizerNodeTest, MoreThanOnePluginIsRefused)
{
  LocalizerNode node(
    Parameters().set("localizer_types", std::vector<std::string>{"p1", "p2"})
    .set("p1.plugin", "easynav_localizer/DummyLocalizer").set("p2.plugin",
    "easynav_localizer/DummyLocalizer").arguments());
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Unconfigured);
}

TEST_F(LocalizerNodeTest, APluginThatDoesNotExistRefusesTheConfiguration)
{
  for (const char * plugin : {"easynav_localizer/NoSuchPlugin", "", "not even a class"}) {
    LocalizerNode node(with_plugin(plugin).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
    EXPECT_EQ(node.state(), State::Unconfigured) << plugin;
    // Nothing is left half loaded: it does nothing, and can be tried again.
    in_cycles(
      node, [&](crom::Cycle & cycle) {
        node.cycle_rt(cycle);
        node.cycle(cycle);
      });
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
  }
}

TEST_F(LocalizerNodeTest, ARateThatIsNoneRefusesTheConfiguration)
{
  for (const char * which : {"mine.freq", "mine.rt_freq"}) {
    LocalizerNode node(with_plugin().set(which, 0.0).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << which;
  }
}

TEST_F(LocalizerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  LocalizerNode node(with_plugin().arguments());
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << "round " << i;
    in_cycles(
      node, [&](crom::Cycle & cycle) {
        node.cycle_rt(cycle);
        node.cycle(cycle);
      }, 2);
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << "round " << i;
    ASSERT_EQ(node.state(), State::Unconfigured) << "round " << i;
  }
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
}

TEST_F(LocalizerNodeTest, ShutdownFromAnyStateEndsIt)
{
  for (int stage = 0; stage < 3; ++stage) {
    LocalizerNode node(with_plugin().arguments());
    if (stage >= 1) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));}
    if (stage >= 2) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));}
    easynav::make_transition(node, crom::Transition::Shutdown);
    EXPECT_EQ(node.state(), State::Finalized) << stage;
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
    in_cycles(
      node, [&](crom::Cycle & cycle) {
        node.cycle_rt(cycle);
        node.cycle(cycle);
      });
  }
}

TEST_F(LocalizerNodeTest, EachOfItsUpdatesHasTheRateOfThePlugin)
{
  LocalizerNode by_default(with_plugin().arguments());
  EXPECT_DOUBLE_EQ(by_default.get_rt_frequency(), 10.0);
  EXPECT_DOUBLE_EQ(by_default.get_frequency(), 10.0);
  LocalizerNode node(with_plugin().set("mine.rt_freq", 50.0).set("mine.freq", 5.0).arguments());
  EXPECT_DOUBLE_EQ(node.get_rt_frequency(), 50.0);
  EXPECT_DOUBLE_EQ(node.get_frequency(), 5.0);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_DOUBLE_EQ(node.get_rt_frequency(), 50.0);
}

TEST_F(LocalizerNodeTest, TheDummyLocalizerTellsWhereTheOdometryFrameIs)
{
  LocalizerNode node(with_plugin().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component asker("asker", "/", Parameters().arguments());
  auto tf = asker.tf();
  crom::Time now;
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      node.cycle_rt(cycle);
    });
  tf.update();
  const auto found = tf.latest("map", "odom");
  ASSERT_TRUE(found) << tf.why();
  EXPECT_EQ(found->stamp, now) << "stamped with the time of the cycle";
  EXPECT_DOUBLE_EQ(found->transform.translation[0], 0.0);
  EXPECT_DOUBLE_EQ(found->transform.rotation[3], 1.0);
}

TEST_F(LocalizerNodeTest, EachUpdateTakesTheTimeItIsToldTo)
{
  LocalizerNode node(
    with_plugin().set("mine.cycle_time_rt", 0.01).set("mine.cycle_time_nort", 0.03).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto report = in_cycles(
    node, [&](crom::Cycle & cycle) {node.cycle_rt(cycle);}, 2);
  EXPECT_GE(report.max_step, std::chrono::milliseconds(10));
  EXPECT_LT(report.max_step, std::chrono::milliseconds(30));
  report = in_cycles(
    node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
  EXPECT_GE(report.max_step, std::chrono::milliseconds(30));
}

// ─── The pose of the robot on /odometry/filtered ─────────────────────────────────────────────

namespace
{

// A pose with a stamp of its own, later than every one before: new data.
crom::nav_msgs::msg::Odometry pose_at(double x, double y, const std::string & frame = "map")
{
  static std::int32_t second = 0;
  crom::nav_msgs::msg::Odometry pose;
  pose.header.frame_id = frame;
  pose.header.stamp.sec = ++second;
  pose.pose.pose.position.x = x;
  pose.pose.pose.position.y = y;
  pose.pose.pose.orientation.w = 1.0;
  return pose;
}

}  // namespace

TEST_F(LocalizerNodeTest, AValidPoseIsPublishedFromEitherCycle)
{
  easynav::set_tf_info(easynav::TFInfo());
  LocalizerNode node(Parameters().arguments());
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto robot_pose = controller.connect_in<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  EXPECT_EQ(robot_pose.get(), nullptr);

  node.give(pose_at(1.0, 2.0), true);
  ASSERT_NE(robot_pose.get(), nullptr);
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.y, 2.0);

  // From the other cycle: the latest of both is what is read.
  node.give(pose_at(3.0, 4.0), false);
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 3.0);
  node.give(pose_at(5.0, 6.0), true);
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 5.0);
}

TEST_F(LocalizerNodeTest, APoseThatIsNotValidIsNotPublishedAndIsReported)
{
  easynav::set_tf_info(easynav::TFInfo());
  LocalizerNode node(Parameters().arguments());
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto robot_pose = controller.connect_in<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  node.give(pose_at(1.0, 2.0), true);
  ASSERT_TRUE(robot_pose.updated());
  (void)robot_pose.get();

  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<crom::nav_msgs::msg::Odometry> invalid;
  invalid.push_back(pose_at(nan, 0.0));
  invalid.push_back(pose_at(0.0, std::numeric_limits<double>::infinity()));
  invalid.push_back(pose_at(0.0, 0.0, "odom"));  // Not in the map frame
  invalid.push_back(pose_at(0.0, 0.0));
  invalid.back().pose.pose.orientation.w = 0.0;  // No rotation at all
  invalid.push_back(pose_at(0.0, 0.0));
  invalid.back().pose.pose.orientation.x = nan;
  for (const auto & pose : invalid) {
    for (const bool realtime : {true, false}) {
      easynav::testing::LogCapture log;
      node.give(pose, realtime);
      EXPECT_FALSE(robot_pose.updated()) << "nothing new: the last valid one ages";
      EXPECT_LE(log.count({"not valid", "not published"}, "ERROR"), 1u);
    }
  }
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 1.0);

  // A rotation of half a turn has w = 0 and is one.
  auto turned = pose_at(7.0, 0.0);
  turned.pose.pose.orientation.w = 0.0;
  turned.pose.pose.orientation.z = 1.0;
  node.give(turned, false);
  ASSERT_TRUE(robot_pose.updated());
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 7.0);
}

TEST_F(LocalizerNodeTest, TheLastPoseOutlivesAConfigureAgain)
{
  easynav::set_tf_info(easynav::TFInfo());
  LocalizerNode node(with_plugin().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  node.give(pose_at(4.0, -1.0), true);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  // What a localizer that starts again finds, to go on from there.
  crom::Component later("later", "/", Parameters().arguments());
  auto robot_pose = later.connect_in<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  ASSERT_NE(robot_pose.get(), nullptr);
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 4.0);
}

TEST_F(LocalizerNodeTest, APoseIsPublishedOncePerNewStampSoThatItAgesWhenTheDataStops)
{
  easynav::set_tf_info(easynav::TFInfo());
  LocalizerNode node(Parameters().arguments());
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto robot_pose = controller.connect_in<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  auto at = [](double x, std::int32_t sec) {
      auto pose = pose_at(x, 0.0);
      pose.header.stamp.sec = sec;
      return pose;
    };
  for (const bool realtime : {true, false}) {
    node.give(at(1.0, 1000), realtime);
    ASSERT_TRUE(robot_pose.updated()) << realtime;
    (void)robot_pose.get();
    // The same stamp again (no new odometry): nothing is published, the pose ages.
    node.give(at(2.0, 1000), realtime);
    EXPECT_FALSE(robot_pose.updated()) << realtime;
    // An older one neither.
    node.give(at(3.0, 999), realtime);
    EXPECT_FALSE(robot_pose.updated()) << realtime;
    // A newer one goes out.
    node.give(at(4.0, 1001), realtime);
    ASSERT_TRUE(robot_pose.updated()) << realtime;
    EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 4.0);
  }
  // Each cycle counts its own: the other one may publish what this one already did.
  node.give(at(5.0, 2000), true);
  (void)robot_pose.get();
  node.give(at(6.0, 2000), false);
  ASSERT_TRUE(robot_pose.updated());
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 6.0);
  // After a cleanup it starts again: a reconfigured localizer may begin at any stamp.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  node.give(at(7.0, 1), true);
  ASSERT_TRUE(robot_pose.updated());
  EXPECT_DOUBLE_EQ(robot_pose.get()->pose.pose.position.x, 7.0);
}
