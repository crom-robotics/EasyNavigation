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

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_core/MapsManagerBase.hpp"
#include "easynav_core/PlannerMethodBase.hpp"

using easynav::testing::in_cycles;
using easynav::testing::LogCapture;
using easynav::testing::Parameters;

namespace
{

// What a plugin under test does in each update.
enum class Does {WORK, THROW_STD, THROW_OTHER};

void act(Does does, const std::string & where)
{
  if (does == Does::THROW_STD) {throw std::runtime_error(where + " failed");}
  if (does == Does::THROW_OTHER) {throw 42;}  // NOLINT: not a std::exception, on purpose
}

class MockMethod : public easynav::MethodBase
{
public:
  void on_initialize() override
  {
    ++initialized;
    gain = parameter("gain", 1.5);
    count = parameter("count", 3);
    label = parameter("label", "plain");
    weights = parameter("weights", std::vector<double>{1.0, 2.0});
  }

  using MethodBase::get_robot_geometry;
  using MethodBase::update_rt_span;
  using MethodBase::update_span;

  int initialized {0};
  double gain {0.0};
  std::int64_t count {0};
  std::string label;
  std::vector<double> weights;
};

class TestLocalizer : public easynav::LocalizerMethodBase
{
public:
  Does does {Does::WORK};
  bool throw_on_last_known_pose {false};
  int updates {0}, updates_rt {0};
  std::vector<crom::geometry_msgs::msg::PoseWithCovarianceStamped> last_known;
  // What had already run when the last known pose was handed.
  int updates_before_last_known {-1};
  crom::Time now;
  // The poses its updates give, before they do what `does` says.
  std::optional<crom::nav_msgs::msg::Odometry> gives_rt, gives;

  using LocalizerMethodBase::set_pose;

protected:
  void update_rt(crom::Cycle & cycle) override
  {
    ++updates_rt;
    now = cycle.now();
    if (gives_rt) {set_pose(*gives_rt);}
    act(does, "update_rt");
  }

  void update(crom::Cycle &) override
  {
    ++updates;
    if (gives) {set_pose(*gives);}
    act(does, "update");
  }

  void on_last_known_pose(const crom::geometry_msgs::msg::PoseWithCovarianceStamped & pose) override
  {
    updates_before_last_known = updates + updates_rt;
    last_known.push_back(pose);
    if (throw_on_last_known_pose) {throw std::runtime_error("no use for it");}
  }
};

class TestPlanner : public easynav::PlannerMethodBase
{
public:
  Does does {Does::WORK};
  int updates {0};
  std::optional<crom::nav_msgs::msg::Path> gives;  // Given before it does what `does` says.

protected:
  void update(crom::Cycle &) override
  {
    ++updates;
    if (gives) {set_path(*gives);}
    act(does, "update");
  }
};

class TestMapsManager : public easynav::MapsManagerBase
{
public:
  Does does {Does::WORK};
  int updates {0};

protected:
  void update(crom::Cycle &) override
  {
    ++updates;
    act(does, "update");
  }
};

class TestController : public easynav::ControllerMethodBase
{
public:
  Does does {Does::WORK};
  // Fails in the cycles whose number (from 1) is a multiple of this; 0: never.
  int fail_every {0};
  int updates {0};
  bool gives_nothing {false};

  using ControllerMethodBase::get_deprecated_parameter;

protected:
  void update_rt(crom::Cycle & cycle) override
  {
    ++updates;
    if (gives_nothing) {return;}
    crom::geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = easynav::to_stamp(cycle.now());
    cmd.twist.linear.x = 0.4;
    set_command(cmd);
    if (fail_every > 0 && updates % fail_every == 0) {throw std::runtime_error("no solution");}
    act(does, "update_rt");
  }
};

// The robot limits, as the controller node owns them.
class Limits : public easynav::RobotLimitsProvider
{
public:
  easynav::RobotLimits get_robot_limits() const override {return limits;}
  bool is_robot_limit_configured(const std::string & field) const override
  {
    return configured.count(field) > 0;
  }
  void set_robot_limits(const easynav::RobotLimits & set) override {limits = set;}

  easynav::RobotLimits limits;
  std::set<std::string> configured;
};

crom::nav_msgs::msg::Odometry pose_at(double x, double y, const std::string & frame = "map")
{
  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = frame;
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.orientation.w = 1.0;
  return odom;
}

}  // namespace

class CoreMethodTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
  }

  // A component of the test, with the parameters it is given.
  crom::Component & node(const Parameters & parameters = Parameters())
  {
    nodes_.push_back(
      std::make_unique<crom::Component>(
        "test_node_" + std::to_string(nodes_.size()), "/", parameters.arguments()));
    return *nodes_.back();
  }

  easynav::testing::Domain domain_;
  std::vector<std::unique_ptr<crom::Component>> nodes_;
  // What was published as the robot's pose, by a localizer that was there before.
  crom::Component localizer_node_ {"localizer_node", "/", Parameters().arguments()};
  crom::Out<crom::nav_msgs::msg::Odometry> pose_out_ {
    localizer_node_.connect_out<crom::nav_msgs::msg::Odometry>("/odometry/filtered")};
};

// ─── MethodBase ──────────────────────────────────────────────────────────────────────────────

TEST_F(CoreMethodTest, BeforeItIsInitializedAPluginHasNoComponent)
{
  MockMethod method;
  EXPECT_EQ(method.get_plugin_name(), "");
  EXPECT_THROW((void)method.get_component(), std::runtime_error);
  EXPECT_THROW((void)method.update_span(), std::runtime_error);
  EXPECT_THROW((void)method.update_rt_span(), std::runtime_error);
  EXPECT_EQ(method.initialized, 0);
}

TEST_F(CoreMethodTest, UpdatingAPluginThatWasNotInitializedIsAnError)
{
  auto & component = node();
  TestPlanner planner;
  TestController controller;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_THROW(planner.internal_update(cycle), std::runtime_error);
      EXPECT_THROW((void)controller.internal_update_rt(cycle), std::runtime_error);
    });
  EXPECT_EQ(planner.updates, 0) << "the plugin itself is never called";
  EXPECT_EQ(controller.updates, 0);
}

TEST_F(CoreMethodTest, ItsUpdatesAreTracedWithItsName)
{
  auto & component = node();
  MockMethod method;
  method.initialize(component, "mpc");
  EXPECT_EQ(method.update_span().str(), "mpc.update");
  EXPECT_EQ(method.update_rt_span().str(), "mpc.update_rt");
  // Initialized again, with another name: the new one.
  method.initialize(component, "other");
  EXPECT_EQ(method.update_span().str(), "other.update");
}

TEST_F(CoreMethodTest, APluginHasItsOwnLinesForPeople)
{
  auto & component = node();
  MockMethod method;
  method.initialize(component, "mpc");
  auto view = method.text_view("horizon");
  EXPECT_EQ(view.topic(), component.name() + "/mpc/horizon");
  // Nobody reads it: the text is not even made.
  int made = 0;
  const auto text = [&](bool) {
      ++made;
      return std::optional<std::string>("20 steps of 0.1 s");
    };
  EXPECT_FALSE(view.show(text));
  EXPECT_EQ(made, 0);
  crom::Component outside("outside", "/", easynav::testing::Parameters().arguments());
  auto in = outside.connect_in<crom::std_msgs::msg::String>(
    component.node_namespace() + (component.node_namespace() == "/" ? "" : "/") +
    component.name() + "/mpc/horizon/stringview");
  EXPECT_TRUE(view.show(text));
  ASSERT_NE(in.get(), nullptr);
  EXPECT_EQ(in.get()->data, "20 steps of 0.1 s");
  // Two lines of a plugin are two views.
  auto other = method.text_view("cost");
  EXPECT_EQ(other.topic(), component.name() + "/mpc/cost");
}

TEST_F(CoreMethodTest, InitializeGivesItsComponentItsNameAndItsParameters)
{
  auto & component = node();
  MockMethod method;
  method.initialize(component, "mock");
  EXPECT_EQ(&method.get_component(), &component);
  EXPECT_EQ(method.get_plugin_name(), "mock");
  EXPECT_EQ(method.initialized, 1);
  // Nothing given: the defaults, and ten times per second.
  EXPECT_DOUBLE_EQ(method.gain, 1.5);
  EXPECT_EQ(method.count, 3);
  EXPECT_EQ(method.label, "plain");
  EXPECT_EQ(method.weights, (std::vector<double>{1.0, 2.0}));
  EXPECT_DOUBLE_EQ(method.get_rt_frequency(), 10.0);
  EXPECT_DOUBLE_EQ(method.get_frequency(), 10.0);
}

TEST_F(CoreMethodTest, ItsTopicsCarryTheNamesOfTheNodeAndThePlugin)
{
  MockMethod method;
  EXPECT_THROW((void)method.topic("path"), std::runtime_error);
  method.initialize(node(), "mock");
  EXPECT_EQ(method.topic("path"), "test_node_0/mock/path");
  method.initialize(node(), "other");
  EXPECT_EQ(method.topic("path"), "test_node_1/other/path");
}

TEST_F(CoreMethodTest, TransformsOfEachKindOfCycleAreKeptApart)
{
  auto & component = node();
  auto told = component.tf_broadcaster();
  MockMethod method;
  EXPECT_THROW((void)method.get_tf(), std::runtime_error);
  EXPECT_THROW((void)method.get_rt_tf(), std::runtime_error);
  method.initialize(component, "mock");
  // Asked for again, each is the same one.
  EXPECT_EQ(&method.get_tf(), &method.get_tf());
  EXPECT_EQ(&method.get_rt_tf(), &method.get_rt_tf());
  EXPECT_NE(&method.get_tf(), &method.get_rt_tf());

  crom::Time stamp;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      stamp = cycle.now();
      told.send("map", "odom", stamp, crom::Transform::from_xy_yaw(1.0, 2.0, 0.0));
    });
  bool seen = false, seen_rt = false;
  in_cycles(
    component, [&](crom::Cycle &) {
      seen = seen || method.get_tf().at("map", "odom", stamp).has_value();
    }, 20);
  easynav::testing::in_rt_cycles(
    component, [&](crom::Cycle &) {
      seen_rt = seen_rt || method.get_rt_tf().at("map", "odom", stamp).has_value();
    }, 20);
  EXPECT_TRUE(seen);
  EXPECT_TRUE(seen_rt);
}

TEST_F(CoreMethodTest, ParametersAreThoseOfThePluginInItsComponent)
{
  auto & component = node(
    Parameters().set("mock.gain", 0.25).set("mock.count", 7).set("mock.label", "fancy")
    .set("mock.weights", std::vector<double>{}).set("mock.rt_freq", 30.0).set("mock.freq", 2.5)
    .set("other.gain", 9.0).set("gain", 8.0));
  MockMethod method;
  method.initialize(component, "mock");
  EXPECT_DOUBLE_EQ(method.gain, 0.25);
  EXPECT_EQ(method.count, 7);
  EXPECT_EQ(method.label, "fancy");
  EXPECT_TRUE(method.weights.empty());
  EXPECT_DOUBLE_EQ(method.get_rt_frequency(), 30.0);
  EXPECT_DOUBLE_EQ(method.get_frequency(), 2.5);
  // Another plugin of the same component, its own values.
  MockMethod other;
  other.initialize(component, "other");
  EXPECT_DOUBLE_EQ(other.gain, 9.0);
  EXPECT_EQ(other.count, 3);
}

TEST_F(CoreMethodTest, APluginThatIsMadeAgainKeepsWhatWasChanged)
{
  auto & component = node(Parameters().set("mock.gain", 0.25));
  {
    MockMethod first;
    first.initialize(component, "mock");
    EXPECT_DOUBLE_EQ(first.gain, 0.25);
  }
  // Changed while it runs (from outside, or by the system), then loaded again.
  component.param("mock.gain", 0.0).set(0.75);
  MockMethod second;
  second.initialize(component, "mock");
  EXPECT_DOUBLE_EQ(second.gain, 0.75);
}

TEST_F(CoreMethodTest, InvalidFrequenciesAreRejected)
{
  int n = 0;
  for (const char * which : {"rt_freq", "freq"}) {
    for (const double bad : {0.0, -1.0, -0.001}) {
      const std::string plugin = "bad" + std::to_string(n++);
      auto & component = node(Parameters().set(plugin + "." + which, bad));
      MockMethod method;
      try {
        method.initialize(component, plugin);
        FAIL() << which << " = " << bad << " was accepted";
      } catch (const std::runtime_error & e) {
        const std::string what = e.what();
        EXPECT_NE(what.find(plugin + "." + which), std::string::npos) << what;
        EXPECT_NE(what.find("must be finite and > 0.0"), std::string::npos) << what;
      }
      EXPECT_EQ(method.initialized, 0) << "its setup ran with rates that are none";
    }
    // What is not a number is refused where the parameter is read, by its name.
    for (const char * bad : {"fast", "inf", "-inf", "nan"}) {
      const std::string plugin = "bad" + std::to_string(n++);
      auto & component = node(Parameters().set(plugin + "." + which, bad));
      MockMethod method;
      try {
        method.initialize(component, plugin);
        FAIL() << which << " = " << bad << " was accepted";
      } catch (const std::runtime_error & e) {
        EXPECT_NE(std::string(e.what()).find(plugin + "." + which), std::string::npos) << e.what();
      }
      EXPECT_EQ(method.initialized, 0);
    }
  }
}

TEST_F(CoreMethodTest, DeprecatedGeometryNamesAreRelativeToThePlugin)
{
  auto & component = node(
    Parameters().set("mock.robot_radius", 0.25).set("robot_radius", 0.9)
    .set("other.robot_radius", 0.1));
  MockMethod method;
  method.initialize(component, "mock");
  LogCapture log;
  EXPECT_DOUBLE_EQ(method.get_robot_geometry({"robot_radius", "", ""}).radius, 0.25);
  EXPECT_DOUBLE_EQ(method.get_robot_geometry().radius, 0.3) << "no deprecated names";
  EXPECT_EQ(log.count({"'mock.robot_radius' is deprecated"}), 1u);
  // The system's geometry wins.
  easynav::RobotGeometryRegistry::getInstance()->set_geometry(
    easynav::RobotGeometry{0.7, 0.5, 1.2}, {"radius"});
  EXPECT_DOUBLE_EQ(method.get_robot_geometry({"robot_radius", "", ""}).radius, 0.7);
}

// ─── A plugin that fails does not bring EasyNav down ─────────────────────────────────────────

TEST_F(CoreMethodTest, UpdatesRunInTheirCycleAndSeeItsTime)
{
  auto & component = node();
  TestLocalizer localizer;
  TestPlanner planner;
  TestMapsManager maps;
  TestController controller;
  localizer.initialize(component, "localizer");
  planner.initialize(component, "planner");
  maps.initialize(component, "maps");
  controller.initialize(component, "controller");
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      localizer.internal_update_rt(cycle);
      EXPECT_EQ(localizer.now, cycle.now());
      localizer.internal_update(cycle);
      maps.internal_update(cycle);
      planner.internal_update(cycle);
      const auto cmd = controller.internal_update_rt(cycle);
      ASSERT_TRUE(cmd.has_value());
      EXPECT_EQ(easynav::to_time(cmd->header.stamp), cycle.now());
      EXPECT_DOUBLE_EQ(cmd->twist.linear.x, 0.4);
    }, 4);
  // Every cycle, each of them once: when they run is decided outside.
  EXPECT_EQ(localizer.updates_rt, 4);
  EXPECT_EQ(localizer.updates, 4);
  EXPECT_EQ(maps.updates, 4);
  EXPECT_EQ(planner.updates, 4);
  EXPECT_EQ(controller.updates, 4);
}

TEST_F(CoreMethodTest, ExceptionsOfAnyKindAreContainedAndThePluginKeepsBeingCalled)
{
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    auto & component = node();
    TestLocalizer localizer;
    TestPlanner planner;
    TestMapsManager maps;
    TestController controller;
    localizer.initialize(component, "localizer");
    planner.initialize(component, "planner");
    maps.initialize(component, "maps");
    controller.initialize(component, "controller");
    localizer.does = planner.does = maps.does = controller.does = does;
    LogCapture log;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        EXPECT_NO_THROW(localizer.internal_update_rt(cycle));
        EXPECT_NO_THROW(localizer.internal_update(cycle));
        EXPECT_NO_THROW(maps.internal_update(cycle));
        EXPECT_NO_THROW(planner.internal_update(cycle));
        EXPECT_NO_THROW(controller.internal_update_rt(cycle));
      }, 3);
    EXPECT_EQ(localizer.updates_rt, 3);
    EXPECT_EQ(localizer.updates, 3);
    EXPECT_EQ(maps.updates, 3);
    EXPECT_EQ(planner.updates, 3);
    EXPECT_EQ(controller.updates, 3);
    // Told, and not in every cycle: at most once per second from each place.
    EXPECT_LE(log.count({"xception in update"}, "ERROR"), 10u);
  }
}

TEST_F(CoreMethodTest, APlannerGivesItsPathForOneUpdateOnly)
{
  auto & component = node();
  TestPlanner planner;
  planner.initialize(component, "planner");
  EXPECT_FALSE(planner.take_path()) << "nothing before any update";

  crom::nav_msgs::msg::Path three;
  three.header.frame_id = "map";
  three.poses.resize(3);
  planner.gives = three;
  in_cycles(component, [&](crom::Cycle & cycle) {planner.internal_update(cycle);});
  auto taken = planner.take_path();
  ASSERT_TRUE(taken);
  EXPECT_EQ(taken->poses.size(), 3u);
  EXPECT_EQ(taken->header.frame_id, "map");
  EXPECT_FALSE(planner.take_path()) << "taken once";

  // Given and not taken, then an update that gives nothing: nothing, not the old one.
  in_cycles(component, [&](crom::Cycle & cycle) {planner.internal_update(cycle);});
  planner.gives.reset();
  in_cycles(component, [&](crom::Cycle & cycle) {planner.internal_update(cycle);});
  EXPECT_FALSE(planner.take_path());

  // Given and then failed: what it gave in that update is not published.
  planner.gives = three;
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    planner.does = does;
    LogCapture log;
    in_cycles(component, [&](crom::Cycle & cycle) {planner.internal_update(cycle);});
    EXPECT_FALSE(planner.take_path());
  }
  planner.does = Does::WORK;
  in_cycles(component, [&](crom::Cycle & cycle) {planner.internal_update(cycle);});
  EXPECT_TRUE(planner.take_path()) << "and when it works again, it gives again";
}

TEST_F(CoreMethodTest, WhatFailedIsToldWithTheNameOfThePlugin)
{
  auto & component = node();
  TestPlanner planner;
  planner.initialize(component, "astar");
  planner.does = Does::THROW_STD;
  LogCapture log;
  // (A message of this kind may have gone out less than a second ago, in another test.)
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  in_cycles(component, [&](crom::Cycle & cycle) {planner.internal_update(cycle);});
  EXPECT_EQ(log.count({"Exception in update() of planner [astar]: update failed"}, "ERROR"), 1u);
}

// ─── The controller stops the robot when it has no command ───────────────────────────────────

TEST_F(CoreMethodTest, AControllerThatFailsStopsTheRobot)
{
  easynav::TFInfo frames;
  frames.robot_frame = "base";
  easynav::set_tf_info(frames);
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    auto & component = node();
    TestController controller;
    controller.initialize(component, "controller");
    controller.does = does;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        // The command it gave before failing is not the one that goes out: a stop.
        const auto cmd = controller.internal_update_rt(cycle);
        ASSERT_TRUE(cmd.has_value());
        EXPECT_EQ(cmd->twist, crom::geometry_msgs::msg::Twist());
        EXPECT_EQ(cmd->header.frame_id, "base");
        EXPECT_EQ(easynav::to_time(cmd->header.stamp), cycle.now());
      }, 2);
  }
}

TEST_F(CoreMethodTest, AControllerRecoversInTheCycleAfterAFailure)
{
  auto & component = node();
  TestController controller;
  controller.initialize(component, "controller");
  controller.fail_every = 3;
  std::vector<double> speeds;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      const auto cmd = controller.internal_update_rt(cycle);
      speeds.push_back(cmd ? cmd->twist.linear.x : -1.0);
    }, 7);
  EXPECT_EQ(speeds, (std::vector<double>{0.4, 0.4, 0.0, 0.4, 0.4, 0.0, 0.4}));
}

TEST_F(CoreMethodTest, AControllerGivesItsCommandForOneUpdateOnly)
{
  auto & component = node();
  TestController controller;
  controller.initialize(component, "controller");
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_TRUE(controller.internal_update_rt(cycle).has_value());
    });
  // An update that gives nothing proposes nothing, not the last one.
  controller.gives_nothing = true;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_FALSE(controller.internal_update_rt(cycle).has_value());
    }, 2);
  controller.gives_nothing = false;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_TRUE(controller.internal_update_rt(cycle).has_value());
    });
}

// ─── Robot limits ────────────────────────────────────────────────────────────────────────────

TEST_F(CoreMethodTest, WithoutAnOwnerTheRobotLimitsAreTheDefaults)
{
  auto & component = node();
  TestController controller;
  controller.initialize(component, "controller");
  const auto limits = controller.get_robot_limits();
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, easynav::RobotLimits().max_linear_vel);
}

TEST_F(CoreMethodTest, TheRobotLimitsAreThoseOfTheirOwner)
{
  auto & component = node();
  Limits owner;
  owner.limits.max_linear_vel = 1.2;
  owner.limits.max_angular_acc = 4.0;
  owner.configured = {"max_linear_vel", "max_angular_acc"};
  TestController controller;
  controller.initialize(component, "controller");
  controller.set_robot_limits_provider(&owner);
  const auto limits = controller.get_robot_limits();
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 1.2);
  EXPECT_DOUBLE_EQ(limits.max_angular_acc, 4.0);
  // The lateral limits default to the linear ones.
  EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 1.2);
  EXPECT_DOUBLE_EQ(owner.limits.max_lateral_vel, 1.2) << "what the smoother enforces too";
}

TEST_F(CoreMethodTest, DeprecatedLimitsApplyUnlessTheOwnerConfiguresThem)
{
  auto & component = node(
    Parameters().set("controller.max_linear_speed", 0.8).set("controller.max_angular_speed", 0.6));
  Limits owner;
  owner.limits.max_angular_vel = 2.0;
  owner.configured = {"max_angular_vel"};
  TestController controller;
  controller.initialize(component, "controller");
  controller.set_robot_limits_provider(&owner);
  easynav::LegacyRobotLimitNames legacy;
  legacy.max_linear_vel = "max_linear_speed";
  legacy.max_angular_vel = "max_angular_speed";
  legacy.max_linear_acc = "max_linear_acc";  // Not given: nothing happens
  LogCapture log;
  const auto limits = controller.get_robot_limits(legacy);
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.8) << "deprecated, and not configured";
  EXPECT_DOUBLE_EQ(limits.max_angular_vel, 2.0) << "configured: the deprecated one is ignored";
  EXPECT_DOUBLE_EQ(limits.max_linear_acc, easynav::RobotLimits().max_linear_acc);
  EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 0.8);
  EXPECT_EQ(
    log.count(
      {"'controller.max_linear_speed' is deprecated: configure "
        "'controller_node.robot_limits.max_linear_vel'"}), 1u);
  EXPECT_EQ(log.count({"'controller.max_angular_speed' is deprecated and ignored"}), 1u);
  EXPECT_EQ(log.count({"max_linear_acc"}), 0u);
}

TEST_F(CoreMethodTest, ADeprecatedParameterOfAPlugin)
{
  auto & component = node(Parameters().set("controller.lookahead", 0.9));
  TestController controller;
  controller.initialize(component, "controller");
  LogCapture log;
  double value = 0.5;
  EXPECT_TRUE(controller.get_deprecated_parameter("lookahead", "controller.horizon", value));
  EXPECT_DOUBLE_EQ(value, 0.9);
  EXPECT_FALSE(controller.get_deprecated_parameter("never_given", "controller.other", value));
  EXPECT_DOUBLE_EQ(value, 0.9) << "untouched";
  EXPECT_EQ(
    log.count({"'controller.lookahead' is deprecated: configure 'controller.horizon'"}), 1u);
  EXPECT_EQ(log.count({"never_given"}), 0u);
}

// ─── The last known pose ─────────────────────────────────────────────────────────────────────

TEST_F(CoreMethodTest, TheLastKnownPoseIsHandedBeforeTheFirstUpdate)
{
  auto & component = node();
  for (const bool realtime_first : {true, false}) {
    TestLocalizer localizer;
    localizer.initialize(component, "localizer");
    pose_out_.set(pose_at(1.5, -2.0));
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        if (realtime_first) {
          localizer.internal_update_rt(cycle);
          localizer.internal_update(cycle);
        } else {
          localizer.internal_update(cycle);
          localizer.internal_update_rt(cycle);
        }
      }, 3);
    // Once, whichever of its updates comes first, and before it.
    ASSERT_EQ(localizer.last_known.size(), 1u);
    EXPECT_EQ(localizer.updates_before_last_known, 0);
    EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.position.x, 1.5);
    EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.position.y, -2.0);
    EXPECT_EQ(localizer.last_known[0].header.frame_id, "map");
    EXPECT_EQ(localizer.updates + localizer.updates_rt, 6);
  }
}

TEST_F(CoreMethodTest, EachNewLocalizerGetsTheLastKnownPoseOfThen)
{
  auto & component = node();
  for (const double x : {1.0, 2.0}) {
    TestLocalizer localizer;
    localizer.initialize(component, "localizer");
    pose_out_.set(pose_at(x, 0.0));
    in_cycles(
      component, [&](crom::Cycle & cycle) {localizer.internal_update(cycle);});
    ASSERT_EQ(localizer.last_known.size(), 1u);
    EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.position.x, x);
  }
}

TEST_F(CoreMethodTest, OnAFreshStartThereIsNoLastKnownPose)
{
  auto & component = node();
  TestLocalizer localizer;
  localizer.initialize(component, "localizer");
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      localizer.internal_update_rt(cycle);
      // A pose that appears later (the localizer's own) is not a last known one.
      pose_out_.set(pose_at(1.0, 1.0));
    }, 3);
  EXPECT_TRUE(localizer.last_known.empty());
  EXPECT_EQ(localizer.updates_rt, 3);
}

TEST_F(CoreMethodTest, LastKnownPosesThatMakeNoSenseAreIgnored)
{
  auto & component = node();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<crom::nav_msgs::msg::Odometry> invalid;
  invalid.push_back(pose_at(1.0, 1.0, "odom"));  // Not in the map frame
  invalid.push_back(pose_at(nan, 1.0));
  invalid.push_back(pose_at(1.0, std::numeric_limits<double>::infinity()));
  invalid.push_back(pose_at(1.0, 1.0));
  invalid.back().pose.pose.orientation.w = 0.0;  // No rotation at all
  invalid.push_back(pose_at(1.0, 1.0));
  invalid.back().pose.pose.orientation.z = nan;
  for (const auto & pose : invalid) {
    TestLocalizer localizer;
    localizer.initialize(component, "localizer");
    pose_out_.set(pose);
    in_cycles(
      component, [&](crom::Cycle & cycle) {localizer.internal_update_rt(cycle);});
    EXPECT_TRUE(localizer.last_known.empty());
    EXPECT_EQ(localizer.updates_rt, 1) << "and it runs all the same";
  }
  // A rotation of half a turn has w = 0 and is a rotation.
  TestLocalizer localizer;
  localizer.initialize(component, "localizer");
  auto turned = pose_at(1.0, 1.0);
  turned.pose.pose.orientation.w = 0.0;
  turned.pose.pose.orientation.z = 1.0;
  pose_out_.set(turned);
  in_cycles(
    component, [&](crom::Cycle & cycle) {localizer.internal_update_rt(cycle);});
  EXPECT_EQ(localizer.last_known.size(), 1u);
}

TEST_F(CoreMethodTest, AHookThatThrowsDoesNotStopTheLocalizer)
{
  auto & component = node();
  TestLocalizer localizer;
  localizer.initialize(component, "amcl");
  localizer.throw_on_last_known_pose = true;
  pose_out_.set(pose_at(1.0, 1.0));
  LogCapture log;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_NO_THROW(localizer.internal_update_rt(cycle));
    }, 2);
  EXPECT_EQ(localizer.last_known.size(), 1u) << "not tried again";
  EXPECT_EQ(localizer.updates_rt, 2);
  EXPECT_EQ(
    log.count({"Localizer [amcl] could not reuse the last known pose: no use for it"}), 1u);
}

TEST_F(CoreMethodTest, AnUpdateGivesItsOwnPoseAndNoOther)
{
  auto & component = node();
  TestLocalizer localizer;
  localizer.initialize(component, "localizer");
  localizer.gives_rt = pose_at(1.0, 0.0);
  localizer.gives = pose_at(2.0, 0.0);
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      const auto rt = localizer.internal_update_rt(cycle);
      const auto other = localizer.internal_update(cycle);
      ASSERT_TRUE(rt && other);
      EXPECT_DOUBLE_EQ(rt->pose.pose.position.x, 1.0);
      EXPECT_DOUBLE_EQ(other->pose.pose.position.x, 2.0);
    }, 2);

  // An update that gives nothing gives nothing, not what the last one gave.
  localizer.gives_rt.reset();
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_FALSE(localizer.internal_update_rt(cycle));
      EXPECT_TRUE(localizer.internal_update(cycle));
    });

  // Given and then failed: dropped, and the next one that works gives again.
  localizer.gives_rt = pose_at(1.0, 0.0);
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    localizer.does = does;
    LogCapture log;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        EXPECT_FALSE(localizer.internal_update_rt(cycle));
        EXPECT_FALSE(localizer.internal_update(cycle));
      });
  }
  localizer.does = Does::WORK;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_TRUE(localizer.internal_update_rt(cycle));
    });
}

TEST_F(CoreMethodTest, APoseIsOnlyGivenFromAnUpdate)
{
  auto & component = node();
  TestLocalizer localizer;
  localizer.initialize(component, "localizer");
  EXPECT_THROW(localizer.set_pose(pose_at(1.0, 0.0)), std::logic_error);
  // And after an update, the same: nothing is left pointing at it.
  in_cycles(
    component, [&](crom::Cycle & cycle) {(void)localizer.internal_update_rt(cycle);});
  EXPECT_THROW(localizer.set_pose(pose_at(1.0, 0.0)), std::logic_error);
}

TEST_F(CoreMethodTest, TheRealTimeAndTheOtherUpdateNeverMixTheirPoses)
{
  // Each in its thread at once, as their cycles run them: each gets back what it gave.
  auto & rt_component = node();
  auto & other_component = node();
  TestLocalizer localizer;
  localizer.initialize(rt_component, "localizer");
  localizer.gives_rt = pose_at(1.0, 0.0);
  localizer.gives = pose_at(2.0, 0.0);
  constexpr int kUpdates = 2000;
  std::atomic<int> wrong {0};
  std::thread other([&] {
      in_cycles(
        other_component, [&](crom::Cycle & cycle) {
          const auto pose = localizer.internal_update(cycle);
          if (!pose || pose->pose.pose.position.x != 2.0) {++wrong;}
        }, kUpdates);
    });
  in_cycles(
    rt_component, [&](crom::Cycle & cycle) {
      const auto pose = localizer.internal_update_rt(cycle);
      if (!pose || pose->pose.pose.position.x != 1.0) {++wrong;}
    }, kUpdates);
  other.join();
  EXPECT_EQ(wrong.load(), 0);
  EXPECT_EQ(localizer.updates_rt, kUpdates);
  EXPECT_EQ(localizer.updates, kUpdates);
}
