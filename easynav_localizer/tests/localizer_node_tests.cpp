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
#include <cstdint>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_localizer/LocalizerNode.hpp"

using easynav::LocalizerNode;
using easynav::NavState;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = crom::State;
using Odometry = crom::nav_msgs::msg::Odometry;

namespace
{

const char kPose[] = "robot_pose";
const char kPoseLocalizer[] = "easynav_localizer_tests/PoseLocalizer";

// Running cycles makes a component active: the tests run them only between these two.
bool start(LocalizerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Configure) &&
         easynav::make_transition(node, crom::Transition::Activate);
}

bool stop(LocalizerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Deactivate) &&
         easynav::make_transition(node, crom::Transition::Cleanup);
}

// Both cycles of the node, `times` times: the real-time one first.
void run_both(LocalizerNode & node, std::uint64_t times = 1)
{
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      node.cycle_rt(cycle);
      node.cycle(cycle);
    }, times);
}

void run_rt(LocalizerNode & node, std::uint64_t times = 1)
{
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle_rt(cycle);}, times);
}

void run_main(LocalizerNode & node, std::uint64_t times = 1)
{
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, times);
}

// The pose as a part that starts a cycle now reads it.
const Odometry & pose_in(NavState & view)
{
  view.begin_cycle();
  return view.get<Odometry>(kPose);
}

Odometry pose_at(double x, double y, const std::string & frame = "map")
{
  Odometry pose;
  pose.header.frame_id = frame;
  pose.header.stamp.sec = 1;
  pose.pose.pose.position.x = x;
  pose.pose.pose.position.y = y;
  pose.pose.pose.orientation.w = 1.0;
  return pose;
}

}  // namespace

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
  run_both(node, 3);
  EXPECT_FALSE(node.nav_state().main().has(kPose)) << "no pose";
  EXPECT_FALSE(node.nav_state().rt().has(kPose)) << "no pose";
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

// ─── Official cases of the node with the navigation state ───────────────────────────────────

// Official: cycle_rt_returns_false_without_plugin, cycle_without_plugin_does_not_crash.
TEST_F(LocalizerNodeTest, CyclesWithoutPluginLeaveTheNavStateAsItWas)
{
  NavState state;
  LocalizerNode node(Parameters().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run_both(node, 2));
  EXPECT_FALSE(state.has(kPose));
  EXPECT_EQ(state.debug_string(), "");
}

// Official: cycle_rt_with_trigger_executes, cycle_with_plugin_does_not_crash.
TEST_F(LocalizerNodeTest, CyclesWithTheDummyPluginRunAndLeaveNoPose)
{
  NavState state;
  LocalizerNode node(with_plugin().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run_main(node));
  EXPECT_NO_THROW(run_rt(node));
  EXPECT_NO_THROW(run_both(node, 3));
  EXPECT_FALSE(state.has(kPose)) << "the dummy localizer estimates nothing";
}

// ─── The pose of the robot in the navigation state: "robot_pose" ─────────────────────────────

TEST_F(LocalizerNodeTest, ThePluginLeavesThePoseInTheNavStateFromEitherCycle)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  NavState controller = state.view("controller_node");
  LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_FALSE(controller.has(kPose));

  crom::Time now;
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      node.cycle_rt(cycle);
    });
  ASSERT_TRUE(controller.has(kPose));
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.y, 0.0);
  EXPECT_EQ(pose_in(controller).header.frame_id, "map");
  EXPECT_EQ(easynav::to_time(pose_in(controller).header.stamp), now) << "the time of the cycle";

  // From the other cycle: the latest of both is what is read.
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      node.cycle(cycle);
    });
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.y, 1.0);
  EXPECT_EQ(easynav::to_time(pose_in(controller).header.stamp), now);

  run_rt(node, 5);
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.x, 6.0);
  run_both(node, 4);
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.x, 10.0);
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.y, 5.0);
  EXPECT_EQ(state.keys_of<Odometry>(), std::vector<std::string>{kPose});
}

TEST_F(LocalizerNodeTest, EachCycleOfTheNodeSeesWhatTheOtherLeft)
{
  easynav::set_tf_info(easynav::TFInfo());
  LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
  ASSERT_TRUE(start(node));
  // Alone, the node has a state of its own.
  run_rt(node, 2);
  EXPECT_DOUBLE_EQ(pose_in(node.nav_state().main()).pose.pose.position.x, 2.0);
  run_main(node, 3);
  EXPECT_DOUBLE_EQ(pose_in(node.nav_state().rt()).pose.pose.position.y, 3.0);
  EXPECT_EQ(node.nav_state().main().owner(), "localizer_node");
  EXPECT_EQ(node.nav_state().rt().owner(), "localizer_node");
}

TEST_F(LocalizerNodeTest, AViewKeepsThePoseStillUntilItsNextCycle)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  NavState controller = state.view("controller_node");
  LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run_rt(node);
  const Odometry & seen = pose_in(controller);
  EXPECT_DOUBLE_EQ(seen.pose.pose.position.x, 1.0);
  run_rt(node, 3);
  EXPECT_DOUBLE_EQ(seen.pose.pose.position.x, 1.0) << "what a step read does not move";
  EXPECT_DOUBLE_EQ(controller.get<Odometry>(kPose).pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(pose_in(controller).pose.pose.position.x, 4.0);
}

TEST_F(LocalizerNodeTest, ThePoseIsWrittenAsTheNodeAndTheKeyIsNotOpened)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run_both(node);

  // Whether the odometry may write it too is for the system to say, not for this node.
  NavState sensors = state.view("sensors_node");
  try {
    sensors.set(kPose, pose_at(50.0, 50.0));
    FAIL() << "another writer was let in";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("'localizer_node'"), std::string::npos) << e.what();
  }
  EXPECT_DOUBLE_EQ(pose_in(sensors).pose.pose.position.x, 1.0);

  // Opened by the system, both write and the node goes on.
  state.allow_any_writer(kPose);
  EXPECT_NO_THROW(sensors.set(kPose, pose_at(50.0, 50.0)));
  EXPECT_DOUBLE_EQ(pose_in(sensors).pose.pose.position.x, 50.0);
  run_rt(node);
  EXPECT_DOUBLE_EQ(pose_in(sensors).pose.pose.position.x, 2.0);
}

TEST_F(LocalizerNodeTest, WhenAnotherPartOwnsThePoseTheNodeDoesNotConfigure)
{
  // It declares the pose when it configures: refused, it says whose it is, and the pose of its
  // owner stays.
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  NavState sensors = state.view("sensors_node");
  sensors.set(kPose, pose_at(7.0, 8.0));
  LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
  node.use_nav_state(state);
  // Its code for configure fails, and says whose the key is.
  std::string why;
  try {
    (void)start(node);
  } catch (const std::runtime_error & e) {
    why = e.what();
  }
  EXPECT_EQ(node.state(), crom::State::Unconfigured);
  EXPECT_NE(why.find("Another writer"), std::string::npos) << why;
  EXPECT_NE(why.find("\"robot_pose\""), std::string::npos) << why;
  EXPECT_NE(why.find("sensors_node"), std::string::npos) << why;
  EXPECT_DOUBLE_EQ(pose_in(sensors).pose.pose.position.x, 7.0) << "the pose of its owner stays";
  // Opened to others (a sensor in its place), it configures.
  sensors.allow_any_writer(kPose);
  EXPECT_TRUE(start(node));
}

TEST_F(LocalizerNodeTest, AnUpdateThatFailsLeavesThePoseOfTheOtherOne)
{
  easynav::set_tf_info(easynav::TFInfo());
  for (const bool rt_fails : {true, false}) {
    NavState state;
    LocalizerNode node(
      with_plugin(kPoseLocalizer).set(rt_fails ? "mine.fail_rt" : "mine.fail", true).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    EXPECT_NO_THROW(run_both(node, 4));
    const Odometry & pose = pose_in(state);
    EXPECT_DOUBLE_EQ(pose.pose.pose.position.x, rt_fails ? 0.0 : 4.0) << rt_fails;
    EXPECT_DOUBLE_EQ(pose.pose.pose.position.y, rt_fails ? 4.0 : 0.0) << rt_fails;
    EXPECT_EQ(node.state(), State::Active);
  }
}

TEST_F(LocalizerNodeTest, AnUpdateThatFailsAlwaysLeavesNoPose)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  LocalizerNode node(
    with_plugin(kPoseLocalizer).set("mine.fail_rt", true).set("mine.fail", true).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run_both(node, 3));
  EXPECT_FALSE(state.has(kPose));
}

TEST_F(LocalizerNodeTest, APluginMayWriteFromOneCycleOnly)
{
  easynav::set_tf_info(easynav::TFInfo());
  for (const bool only_rt : {true, false}) {
    NavState state;
    LocalizerNode node(
      with_plugin(kPoseLocalizer).set(only_rt ? "mine.write" : "mine.write_rt", false)
      .arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    // The cycle that does not write, first.
    if (only_rt) {run_main(node, 2);} else {run_rt(node, 2);}
    EXPECT_FALSE(state.has(kPose)) << only_rt;
    run_both(node, 3);
    EXPECT_DOUBLE_EQ(pose_in(state).pose.pose.position.x, only_rt ? 3.0 : 0.0);
    EXPECT_DOUBLE_EQ(pose_in(state).pose.pose.position.y, only_rt ? 0.0 : 3.0);
  }
}

// ─── The last known pose and the reconfiguration ─────────────────────────────────────────────

TEST_F(LocalizerNodeTest, TheLastPoseOutlivesAConfigureAgain)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  NavState later = state.view("later");
  LocalizerNode node(with_plugin(kPoseLocalizer).set("mine.x", 100.0).arguments());
  node.use_nav_state(state);
  for (int round = 0; round < 3; ++round) {
    ASSERT_TRUE(start(node)) << round;
    run_both(node, 2);
    // The first plugin starts where it is told; the next ones, where the last one was.
    EXPECT_DOUBLE_EQ(pose_in(later).pose.pose.position.x, 100.0 + 2.0 * (round + 1)) << round;
    EXPECT_DOUBLE_EQ(pose_in(later).pose.pose.position.y, 2.0 * (round + 1)) << round;
    ASSERT_TRUE(stop(node)) << round;
    // Without plugin the pose is still there, as it was.
    ASSERT_TRUE(later.has(kPose));
    EXPECT_DOUBLE_EQ(pose_in(later).pose.pose.position.x, 100.0 + 2.0 * (round + 1)) << round;
  }
}

TEST_F(LocalizerNodeTest, TheLastPoseOutlivesAConfigureAgainInTheStateOfTheNodeAlone)
{
  easynav::set_tf_info(easynav::TFInfo());
  LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
  ASSERT_TRUE(start(node));
  run_rt(node, 4);
  ASSERT_TRUE(stop(node));
  ASSERT_TRUE(start(node));
  // The first update of the new plugin may be either one.
  run_main(node);
  EXPECT_DOUBLE_EQ(pose_in(node.nav_state().rt()).pose.pose.position.x, 4.0);
  EXPECT_DOUBLE_EQ(pose_in(node.nav_state().rt()).pose.pose.position.y, 1.0);
}

TEST_F(LocalizerNodeTest, TheLastPoseOutlivesAConfigurationThatFailsAndTheNode)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  {
    LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    run_rt(node, 3);
    ASSERT_TRUE(stop(node));
    // A plugin that cannot be loaded: nothing is configured, the pose is untouched.
    node.param("mine.plugin", std::string()).set("easynav_localizer/NoSuchPlugin");
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
    EXPECT_DOUBLE_EQ(pose_in(state).pose.pose.position.x, 3.0);
    node.param("mine.plugin", std::string()).set(kPoseLocalizer);
    ASSERT_TRUE(start(node));
    run_rt(node);
    EXPECT_DOUBLE_EQ(pose_in(state).pose.pose.position.x, 4.0);
    easynav::make_transition(node, crom::Transition::Shutdown);
    EXPECT_EQ(node.state(), State::Finalized);
  }
  // The state is of the system: the node gone, the pose is still there.
  ASSERT_TRUE(state.has(kPose));
  EXPECT_DOUBLE_EQ(pose_in(state).pose.pose.position.x, 4.0);
}

TEST_F(LocalizerNodeTest, APoseLeftByAnotherLocalizerIsWhereThePluginStarts)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  // What the localizer before this one left, as the same node.
  NavState before = state.view("localizer_node");
  auto left = pose_at(-3.0, 9.5);
  left.pose.pose.orientation = easynav::quaternion_from_yaw(1.0);
  before.set(kPose, left);
  LocalizerNode node(with_plugin(kPoseLocalizer).set("mine.x", 100.0).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_DOUBLE_EQ(pose_in(before).pose.pose.position.x, -3.0) << "configuring writes nothing";
  run_rt(node);
  const Odometry & pose = pose_in(before);
  EXPECT_DOUBLE_EQ(pose.pose.pose.position.x, -2.0);
  EXPECT_DOUBLE_EQ(pose.pose.pose.position.y, 9.5);
  EXPECT_NEAR(easynav::get_yaw(pose.pose.pose.orientation), 1.0, 1e-12);
}

TEST_F(LocalizerNodeTest, ALastPoseThatIsNotValidIsNotWhereThePluginStarts)
{
  easynav::set_tf_info(easynav::TFInfo());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<Odometry> invalid;
  invalid.push_back(pose_at(nan, 0.0));
  invalid.push_back(pose_at(0.0, std::numeric_limits<double>::infinity()));
  invalid.push_back(pose_at(5.0, 5.0, "odom"));  // Not in the map frame
  invalid.push_back(pose_at(5.0, 5.0, ""));
  invalid.push_back(pose_at(5.0, 5.0));
  invalid.back().pose.pose.orientation.w = 0.0;  // No rotation at all
  invalid.push_back(pose_at(5.0, 5.0));
  invalid.back().pose.pose.orientation.x = nan;
  for (std::size_t i = 0; i < invalid.size(); ++i) {
    NavState state;
    NavState before = state.view("localizer_node");
    before.set(kPose, invalid[i]);
    LocalizerNode node(with_plugin(kPoseLocalizer).set("mine.x", 100.0).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    run_rt(node);
    EXPECT_DOUBLE_EQ(pose_in(before).pose.pose.position.x, 101.0) << "case " << i;
    EXPECT_DOUBLE_EQ(pose_in(before).pose.pose.position.y, 0.0) << "case " << i;
    EXPECT_EQ(pose_in(before).header.frame_id, "map") << "case " << i;
  }

  // A rotation of half a turn has w = 0 and is one.
  NavState state;
  NavState before = state.view("localizer_node");
  auto turned = pose_at(7.0, 0.0);
  turned.pose.pose.orientation.w = 0.0;
  turned.pose.pose.orientation.z = 1.0;
  before.set(kPose, turned);
  LocalizerNode node(with_plugin(kPoseLocalizer).set("mine.x", 100.0).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run_rt(node);
  EXPECT_DOUBLE_EQ(pose_in(before).pose.pose.position.x, 8.0);
}

TEST_F(LocalizerNodeTest, TheStateItIsGivenIsTheOneItWorksOn)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState first;
  NavState second;
  LocalizerNode node(with_plugin(kPoseLocalizer).arguments());
  node.use_nav_state(first);
  ASSERT_TRUE(start(node));
  run_rt(node, 3);
  ASSERT_TRUE(stop(node));

  // Another state has no last pose: the plugin starts from its own.
  node.use_nav_state(second);
  ASSERT_TRUE(start(node));
  run_rt(node);
  EXPECT_DOUBLE_EQ(pose_in(second).pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(pose_in(first).pose.pose.position.x, 3.0) << "the first one is left alone";
  EXPECT_DOUBLE_EQ(pose_in(node.nav_state().main()).pose.pose.position.x, 1.0);
}

// ─── What the navigation state shows of the pose ─────────────────────────────────────────────

TEST_F(LocalizerNodeTest, ThePoseIsShownWithItsPrinter)
{
  easynav::set_tf_info(easynav::TFInfo());
  NavState state;
  LocalizerNode node(
    with_plugin(kPoseLocalizer).set("mine.x", 0.5).set("mine.y", -2.25).set("mine.yaw", 1.5)
    .arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  crom::Time now;
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      node.cycle_rt(cycle);
    });
  const std::string shown = state.debug_string();
  EXPECT_NE(shown.find("\nrobot_pose = {"), std::string::npos) << shown;
  EXPECT_NE(
    shown.find(" } Odometry with pose: (x: 1.500, y: -2.250, z: 0.000, yaw: 1.500)\n"),
    std::string::npos) << shown;
  // Its stamp, in seconds with three decimals.
  char stamp[64];
  std::snprintf(stamp, sizeof(stamp), "{%.3f }", now.seconds());
  EXPECT_NE(shown.find(stamp), std::string::npos) << shown << " without " << stamp;
}

TEST_F(LocalizerNodeTest, ThePrinterShowsAnyOdometryOfTheState)
{
  LocalizerNode node(Parameters().arguments());
  NavState state;
  auto pose = pose_at(-1.0, 2.0);
  pose.pose.pose.position.z = 0.125;
  pose.pose.pose.orientation = easynav::quaternion_from_yaw(-3.0);
  pose.header.stamp.sec = 12;
  pose.header.stamp.nanosec = 500000000;
  state.set("wheel_odometry", pose);
  EXPECT_EQ(
    state.debug_string(),
    "wheel_odometry = {12.500 } Odometry with pose: (x: -1.000, y: 2.000, z: 0.125, "
    "yaw: -3.000)\n");
}

// ─── Its rates ───────────────────────────────────────────────────────────────────────────────

TEST_F(LocalizerNodeTest, TheMostOftenItsRealTimeUpdateRunsIsWhatThePluginSays)
{
  LocalizerNode by_default(with_plugin().arguments());
  EXPECT_DOUBLE_EQ(by_default.get_rt_max_frequency(), 0.0) << "no limit of its own";
  LocalizerNode node(with_plugin().set("mine.rt_max_freq", 30.0).arguments());
  EXPECT_DOUBLE_EQ(node.get_rt_max_frequency(), 30.0);
  // A wrong value is given as it is: the system refuses it.
  LocalizerNode wrong(with_plugin().set("mine.rt_max_freq", -1.0).arguments());
  EXPECT_DOUBLE_EQ(wrong.get_rt_max_frequency(), -1.0);
  LocalizerNode none(Parameters().arguments());
  EXPECT_DOUBLE_EQ(none.get_rt_max_frequency(), 0.0);
  EXPECT_DOUBLE_EQ(none.get_rt_frequency(), 10.0);
  EXPECT_DOUBLE_EQ(none.get_frequency(), 10.0);
}
