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
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_core/MapsManagerBase.hpp"
#include "easynav_core/PlannerMethodBase.hpp"
#include "easynav_common/testing/Initialize.hpp"

using easynav::NavState;
using easynav::testing::in_cycles;
using easynav::testing::LogCapture;
using easynav::testing::Parameters;

using Odometry = crom::nav_msgs::msg::Odometry;
using Path = crom::nav_msgs::msg::Path;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;

namespace
{

// What a plugin under test does in each update.
enum class Does {WORK, THROW_STD, THROW_OTHER};

void act(Does does, const std::string & where)
{
  if (does == Does::THROW_STD) {throw std::runtime_error(where + " failed");}
  if (does == Does::THROW_OTHER) {throw 42;}  // NOLINT: not a std::exception, on purpose
}

// What an update saw of the cycle it ran in.
struct SeenCycle
{
  void look()
  {
    in_cycle = easynav::in_cycle();
    cycle = &easynav::MethodBase::cycle();
    now = cycle->now();
    number = cycle->number();
  }
  bool in_cycle {false};
  const crom::Cycle * cycle {nullptr};
  crom::Time now;
  std::uint64_t number {0};
};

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
    frames = easynav::get_tf_info();
    cycle_at_initialize = easynav::in_cycle();
  }

  using MethodBase::get_robot_geometry;
  using MethodBase::update_rt_span;
  using MethodBase::update_span;

  int initialized {0};
  double gain {0.0};
  std::int64_t count {0};
  std::string label;
  std::vector<double> weights;
  easynav::TFInfo frames;
  bool cycle_at_initialize {true};
};

class TestLocalizer : public easynav::LocalizerMethodBase
{
public:
  using easynav::LocalizerMethodBase::map_to_odom_broadcaster;
  Does does {Does::WORK};
  bool throw_on_last_known_pose {false};
  // How long handing the last known pose takes.
  std::chrono::milliseconds last_known_takes {0};
  std::atomic<int> updates {0}, updates_rt {0};
  std::vector<crom::geometry_msgs::msg::PoseWithCovarianceStamped> last_known;
  // What had already run when the last known pose was handed, and whether it ran in a cycle.
  int updates_before_last_known {-1};
  bool last_known_in_cycle {false};
  std::atomic<bool> last_known_done {false};
  std::atomic<bool> updated_before_last_known_done {false};
  SeenCycle seen_rt, seen;
  // The poses its updates leave, before they do what `does` says.
  std::optional<Odometry> gives_rt, gives;

protected:
  void update_rt(NavState & nav_state) override
  {
    record();
    ++updates_rt;
    seen_rt.look();
    if (gives_rt) {nav_state.set("robot_pose", *gives_rt);}
    act(does, "update_rt");
  }

  void update(NavState & nav_state) override
  {
    record();
    ++updates;
    seen.look();
    if (gives) {nav_state.set("robot_pose", *gives);}
    act(does, "update");
  }

  void on_last_known_pose(const crom::geometry_msgs::msg::PoseWithCovarianceStamped & pose) override
  {
    updates_before_last_known = updates + updates_rt;
    last_known_in_cycle = easynav::in_cycle();
    last_known.push_back(pose);
    std::this_thread::sleep_for(last_known_takes);
    last_known_done = true;
    if (throw_on_last_known_pose) {throw std::runtime_error("no use for it");}
  }

private:
  void record()
  {
    if (!last_known.empty() && !last_known_done) {updated_before_last_known_done = true;}
  }
};

class TestMapsManager : public easynav::MapsManagerBase
{
public:
  Does does {Does::WORK};
  int updates {0};
  SeenCycle seen;

protected:
  void update(NavState & nav_state) override
  {
    ++updates;
    seen.look();
    nav_state.set("map", updates);
    act(does, "update");
  }
};

class TestPlanner : public easynav::PlannerMethodBase
{
public:
  Does does {Does::WORK};
  // Fails in the updates whose number (from 1) is odd.
  bool flaky {false};
  int updates {0};
  SeenCycle seen;
  std::optional<Path> gives;  // Left before it does what `does` says.
  // Another plugin it runs inside its own update, as a part of it, and what it saw after.
  TestMapsManager * part {nullptr};
  SeenCycle seen_after_part;

protected:
  void update(NavState & nav_state) override
  {
    ++updates;
    seen.look();
    if (part != nullptr) {
      part->internal_update(cycle(), nav_state);
      seen_after_part.look();
    }
    if (flaky && updates % 2 == 1) {throw std::runtime_error("flaky");}
    if (flaky) {nav_state.set("ok", nav_state.has("ok") ? nav_state.get<int>("ok") + 1 : 1);}
    if (gives) {nav_state.set("path", *gives);}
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
  double speed {0.4};
  SeenCycle seen;

  using ControllerMethodBase::get_deprecated_parameter;

protected:
  void update_rt(NavState & nav_state) override
  {
    ++updates;
    seen.look();
    if (gives_nothing) {return;}
    TwistStamped cmd;
    cmd.header.stamp = easynav::to_stamp(cycle().now());
    cmd.header.frame_id = "plugin";
    cmd.twist.linear.x = speed;
    nav_state.set("cmd_vel", cmd);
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

Odometry pose_at(double x, double y, const std::string & frame = "map")
{
  Odometry odom;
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
    nav_state_.use(state_);
  }

  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // A component of the test, with the parameters it is given.
  crom::Component & node(const Parameters & parameters = Parameters())
  {
    nodes_.push_back(
      std::make_unique<crom::Component>(
        "test_node_" + std::to_string(nodes_.size()), "/", parameters.arguments()));
    return *nodes_.back();
  }

  // What the rest of EasyNav reads of `key` now.
  template<typename T>
  const T & now_in_state(const std::string & key)
  {
    outside_.begin_cycle();
    return outside_.get<T>(key);
  }

  bool now_has(const std::string & key)
  {
    outside_.begin_cycle();
    return outside_.has(key);
  }

  easynav::testing::Domain domain_;
  std::vector<std::unique_ptr<crom::Component>> nodes_;
  // The navigation state, the views of the node the plugins work for, and one of another.
  NavState state_;
  easynav::NodeNavState nav_state_ {"method_node"};
  NavState outside_ {state_.view("another_node")};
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
  TestLocalizer localizer;
  TestMapsManager maps;
  TestPlanner planner;
  TestController controller;
  // Every time: also when what it would say was said less than a second ago.
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      NavState & nav_state = nav_state_.begin();
      EXPECT_THROW(localizer.internal_update_rt(cycle, nav_state), std::runtime_error);
      EXPECT_THROW(localizer.internal_update(cycle, nav_state), std::runtime_error);
      EXPECT_THROW(maps.internal_update(cycle, nav_state), std::runtime_error);
      EXPECT_THROW(planner.internal_update(cycle, nav_state), std::runtime_error);
      EXPECT_THROW(controller.internal_update_rt(cycle, nav_state), std::runtime_error);
      EXPECT_FALSE(easynav::in_cycle());
    }, 3);
  EXPECT_EQ(localizer.updates + localizer.updates_rt, 0) << "the plugin itself is never called";
  EXPECT_EQ(maps.updates, 0);
  EXPECT_EQ(planner.updates, 0);
  EXPECT_EQ(controller.updates, 0);
  EXPECT_FALSE(now_has("cmd_vel")) << "and nothing is commanded in its name";
}

TEST_F(CoreMethodTest, ItsUpdatesAreTracedWithItsName)
{
  auto & component = node();
  MockMethod method;
  easynav::testing::initialize(method, component, "mpc");
  EXPECT_EQ(method.update_span().str(), "mpc.update");
  EXPECT_EQ(method.update_rt_span().str(), "mpc.update_rt");
  // Initialized again, with another name: the new one.
  easynav::testing::initialize(method, component, "other");
  EXPECT_EQ(method.update_span().str(), "other.update");
}

TEST_F(CoreMethodTest, InitializeGivesItsComponentItsNameAndItsParameters)
{
  auto & component = node();
  MockMethod method;
  easynav::testing::initialize(method, component, "mock");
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
  easynav::testing::initialize(method, node(), "mock");
  EXPECT_EQ(method.topic("path"), "test_node_0/mock/path");
  easynav::testing::initialize(method, node(), "other");
  EXPECT_EQ(method.topic("path"), "test_node_1/other/path");
}

TEST_F(CoreMethodTest, TransformsOfEachKindOfCycleAreKeptApart)
{
  auto & component = node();
  auto told = component.tf_broadcaster();
  MockMethod method;
  EXPECT_THROW((void)method.get_tf(), std::runtime_error);
  EXPECT_THROW((void)method.get_rt_tf(), std::runtime_error);
  easynav::testing::initialize(method, component, "mock");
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

TEST_F(CoreMethodTest, OneTransformTakesTheBytesCromEncodesNotOneLess)
{
  // Frame names of several lengths: each alignment of the two strings.
  const std::vector<std::pair<std::string, std::string>> frames = {
    {"map", "odom"}, {"ab", "abc"}, {"a", "bb"}, {"abc", "defghij"}, {"abcd", "abcdefgh"},
    {"robot_1/map", "robot_1/odom"}, {"abcdefg", "a"}, {"abcdefgh", "abcdefghijklmno"}};
  for (const auto & [parent, child] : frames) {
    SCOPED_TRACE(parent + " -> " + child);
    const std::size_t bytes = easynav::LocalizerMethodBase::one_transform_bytes(parent, child);
    auto & component = node();
    auto fits = component.tf_broadcaster(crom::Options::with_capacity(bytes).as_fixed());
    auto short_one = component.tf_broadcaster(crom::Options::with_capacity(bytes - 1).as_fixed());
    bool sent = false, refused = false;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        fits.send(parent, child, cycle.now(), crom::Transform::from_xy_yaw(1.0, 2.0, 0.5));
        sent = true;
        try {
          short_one.send(parent, child, cycle.now(), crom::Transform());
        } catch (const crom::Error &) {
          refused = true;
        }
      }, 1);
    EXPECT_TRUE(sent);
    EXPECT_TRUE(refused);
  }
}

TEST_F(CoreMethodTest, ALocalizerTellsMapToOdomWithRoomForItsOwnFrames)
{
  easynav::TFInfo frames;
  frames.tf_prefix = "a_robot_with_a_long_name";
  easynav::set_tf_info(frames);
  auto & component = node();
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "test_localizer");
  auto told = localizer.map_to_odom_broadcaster();
  const auto & tf_info = easynav::get_tf_info();
  crom::Time stamp;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      stamp = cycle.now();
      told.send(tf_info.map_frame, tf_info.odom_frame, stamp, crom::Transform());
    }, 1);
  bool seen_rt = false;
  auto & tf = localizer.get_rt_tf();
  easynav::testing::in_rt_cycles(
    component, [&](crom::Cycle &) {
      seen_rt = seen_rt || tf.at(tf_info.map_frame, tf_info.odom_frame, stamp).has_value();
    }, 20);
  EXPECT_TRUE(seen_rt);
  // A transform with a longer child does not fit: the room is that of map -> odom.
  bool refused = false;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      try {
        told.send(tf_info.map_frame, tf_info.robot_footprint_frame, cycle.now(), {});
      } catch (const crom::Error &) {
        refused = true;
      }
    }, 1);
  EXPECT_TRUE(refused);
}

TEST_F(CoreMethodTest, ParametersAreThoseOfThePluginInItsComponent)
{
  auto & component = node(
    Parameters().set("mock.gain", 0.25).set("mock.count", 7).set("mock.label", "fancy")
    .set("mock.weights", std::vector<double>{}).set("mock.rt_freq", 30.0).set("mock.freq", 2.5)
    .set("other.gain", 9.0).set("gain", 8.0));
  MockMethod method;
  easynav::testing::initialize(method, component, "mock");
  EXPECT_DOUBLE_EQ(method.gain, 0.25);
  EXPECT_EQ(method.count, 7);
  EXPECT_EQ(method.label, "fancy");
  EXPECT_TRUE(method.weights.empty());
  EXPECT_DOUBLE_EQ(method.get_rt_frequency(), 30.0);
  EXPECT_DOUBLE_EQ(method.get_frequency(), 2.5);
  // Another plugin of the same component, its own values.
  MockMethod other;
  easynav::testing::initialize(other, component, "other");
  EXPECT_DOUBLE_EQ(other.gain, 9.0);
  EXPECT_EQ(other.count, 3);
}

TEST_F(CoreMethodTest, APluginThatIsMadeAgainKeepsWhatWasChanged)
{
  auto & component = node(Parameters().set("mock.gain", 0.25));
  {
    MockMethod first;
    easynav::testing::initialize(first, component, "mock");
    EXPECT_DOUBLE_EQ(first.gain, 0.25);
  }
  // Changed while it runs (from outside, or by the system), then loaded again.
  component.param("mock.gain", 0.0).set(0.75);
  MockMethod second;
  easynav::testing::initialize(second, component, "mock");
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
        easynav::testing::initialize(method, component, plugin);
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
        easynav::testing::initialize(method, component, plugin);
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
  easynav::testing::initialize(method, component, "mock");
  LogCapture log;
  EXPECT_DOUBLE_EQ(method.get_robot_geometry({"robot_radius", "", ""}).radius, 0.25);
  EXPECT_DOUBLE_EQ(method.get_robot_geometry().radius, 0.3) << "no deprecated names";
  EXPECT_EQ(log.count({"'mock.robot_radius' is deprecated"}), 1u);
  // The system's geometry wins.
  easynav::RobotGeometryRegistry::getInstance()->set_geometry(
    easynav::RobotGeometry{0.7, 0.5, 1.2}, {"radius"});
  EXPECT_DOUBLE_EQ(method.get_robot_geometry({"robot_radius", "", ""}).radius, 0.7);
}

TEST_F(CoreMethodTest, TFInfoPropagatesToDerived)
{
  easynav::TFInfo frames;
  frames.tf_prefix = "robot_1";
  frames.map_frame = "my_map";
  frames.odom_frame = "my_odom";
  frames.robot_frame = "my_base";
  frames.robot_footprint_frame = "my_base_footprint";
  frames.world_frame = "my_world";
  easynav::set_tf_info(frames);
  MockMethod method;
  easynav::testing::initialize(method, node(), "test_plugin");
  EXPECT_EQ(method.frames.tf_prefix, "robot_1");
  EXPECT_EQ(method.frames.map_frame, "robot_1/my_map");
  EXPECT_EQ(method.frames.odom_frame, "robot_1/my_odom");
  EXPECT_EQ(method.frames.robot_frame, "robot_1/my_base");
  EXPECT_EQ(method.frames.robot_footprint_frame, "robot_1/my_base_footprint");
  EXPECT_EQ(method.frames.world_frame, "robot_1/my_world");
}

// ─── The cycle of an update ──────────────────────────────────────────────────────────────────

TEST_F(CoreMethodTest, OutsideAnUpdateAPluginHasNoCycle)
{
  auto & component = node();
  EXPECT_THROW((void)easynav::MethodBase::cycle(), std::logic_error);
  MockMethod method;
  EXPECT_THROW((void)method.cycle(), std::logic_error);
  easynav::testing::initialize(method, component, "mock");
  EXPECT_FALSE(method.cycle_at_initialize) << "its setup is not an update";
  EXPECT_THROW((void)method.cycle(), std::logic_error);
  // In a step of the node, and outside the update of a plugin: none either.
  TestPlanner planner;
  easynav::testing::initialize(planner, component, "planner");
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_THROW((void)planner.cycle(), std::logic_error);
      planner.internal_update(cycle, nav_state_.begin());
      EXPECT_THROW((void)planner.cycle(), std::logic_error) << "it ends with the update";
      EXPECT_FALSE(easynav::in_cycle());
    }, 2);
  EXPECT_THROW((void)planner.cycle(), std::logic_error);
}

TEST_F(CoreMethodTest, UpdatesRunInTheirCycleAndSeeItsTime)
{
  auto & component = node();
  TestLocalizer localizer;
  TestPlanner planner;
  TestMapsManager maps;
  TestController controller;
  easynav::testing::initialize(localizer, component, "localizer");
  easynav::testing::initialize(planner, component, "planner");
  easynav::testing::initialize(maps, component, "maps");
  easynav::testing::initialize(controller, component, "controller");
  std::uint64_t cycles = 0;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      NavState & nav_state = nav_state_.begin();
      localizer.internal_update_rt(cycle, nav_state);
      localizer.internal_update(cycle, nav_state);
      maps.internal_update(cycle, nav_state);
      planner.internal_update(cycle, nav_state);
      controller.internal_update_rt(cycle, nav_state);
      for (const SeenCycle * seen : {&localizer.seen_rt, &localizer.seen, &maps.seen,
        &planner.seen, &controller.seen})
      {
        EXPECT_TRUE(seen->in_cycle);
        EXPECT_EQ(seen->cycle, &cycle);
        EXPECT_EQ(seen->now, cycle.now());
        EXPECT_EQ(seen->number, cycle.number());
      }
      EXPECT_FALSE(easynav::in_cycle());
      // What the controller stamped with the time of its cycle is what the state has.
      const auto & cmd = now_in_state<TwistStamped>("cmd_vel");
      EXPECT_EQ(easynav::to_time(cmd.header.stamp), cycle.now());
      EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.4);
      EXPECT_EQ(now_in_state<int>("map"), static_cast<int>(cycle.number()));
      cycles = cycle.number();
    }, 4);
  // Every cycle, each of them once: when they run is decided outside.
  EXPECT_EQ(cycles, 4u);
  EXPECT_EQ(localizer.updates_rt, 4);
  EXPECT_EQ(localizer.updates, 4);
  EXPECT_EQ(maps.updates, 4);
  EXPECT_EQ(planner.updates, 4);
  EXPECT_EQ(controller.updates, 4);
}

TEST_F(CoreMethodTest, AnUpdateInsideAnUpdateKeepsTheCycleOfTheOuterOne)
{
  auto & component = node();
  TestPlanner planner;
  TestMapsManager part;
  easynav::testing::initialize(planner, component, "planner");
  easynav::testing::initialize(part, component, "part");
  planner.part = &part;
  for (const Does does : {Does::WORK, Does::THROW_STD, Does::THROW_OTHER}) {
    part.does = does;
    LogCapture log;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        planner.internal_update(cycle, nav_state_.begin());
        EXPECT_EQ(part.seen.cycle, &cycle);
        // Back in the outer update, also when the inner one failed.
        EXPECT_TRUE(planner.seen_after_part.in_cycle);
        EXPECT_EQ(planner.seen_after_part.cycle, &cycle);
        EXPECT_EQ(planner.seen_after_part.now, cycle.now());
        EXPECT_FALSE(easynav::in_cycle());
      }, 2);
  }
  EXPECT_EQ(part.updates, 6);
  EXPECT_EQ(planner.updates, 6);
}

TEST_F(CoreMethodTest, TheCycleEndsWithAnUpdateThatFails)
{
  auto & component = node();
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    TestLocalizer localizer;
    TestPlanner planner;
    TestMapsManager maps;
    TestController controller;
    easynav::testing::initialize(localizer, component, "localizer");
    easynav::testing::initialize(planner, component, "planner");
    easynav::testing::initialize(maps, component, "maps");
    easynav::testing::initialize(controller, component, "controller");
    localizer.does = planner.does = maps.does = controller.does = does;
    LogCapture log;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        NavState & nav_state = nav_state_.begin();
        localizer.internal_update_rt(cycle, nav_state);
        EXPECT_FALSE(easynav::in_cycle());
        localizer.internal_update(cycle, nav_state);
        EXPECT_FALSE(easynav::in_cycle());
        maps.internal_update(cycle, nav_state);
        EXPECT_FALSE(easynav::in_cycle());
        planner.internal_update(cycle, nav_state);
        EXPECT_FALSE(easynav::in_cycle());
        controller.internal_update_rt(cycle, nav_state);
        EXPECT_FALSE(easynav::in_cycle());
      });
  }
}

TEST_F(CoreMethodTest, TwoPluginsUpdatedAtOnceSeeEachItsOwnCycle)
{
  // The real-time loop and the other, each in its thread with its component.
  auto & rt_component = node();
  auto & other_component = node();
  TestController controller;
  TestPlanner planner;
  easynav::testing::initialize(controller, rt_component, "controller");
  easynav::testing::initialize(planner, other_component, "planner");
  constexpr int kUpdates = 500;
  std::atomic<int> wrong {0};
  std::thread other([&] {
      in_cycles(
        other_component, [&](crom::Cycle & cycle) {
          planner.internal_update(cycle, nav_state_.begin());
          if (planner.seen.cycle != &cycle || planner.seen.now != cycle.now()) {++wrong;}
        }, kUpdates);
    });
  in_cycles(
    rt_component, [&](crom::Cycle & cycle) {
      controller.internal_update_rt(cycle, nav_state_.begin_rt());
      if (controller.seen.cycle != &cycle || controller.seen.now != cycle.now()) {++wrong;}
    }, kUpdates);
  other.join();
  EXPECT_EQ(wrong.load(), 0);
  EXPECT_EQ(controller.updates, kUpdates);
  EXPECT_EQ(planner.updates, kUpdates);
}

// ─── A plugin that fails does not bring EasyNav down ─────────────────────────────────────────

TEST_F(CoreMethodTest, ExceptionsOfAnyKindAreContainedAndThePluginKeepsBeingCalled)
{
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    auto & component = node();
    TestLocalizer localizer;
    TestPlanner planner;
    TestMapsManager maps;
    TestController controller;
    easynav::testing::initialize(localizer, component, "localizer");
    easynav::testing::initialize(planner, component, "planner");
    easynav::testing::initialize(maps, component, "maps");
    easynav::testing::initialize(controller, component, "controller");
    localizer.does = planner.does = maps.does = controller.does = does;
    LogCapture log;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        NavState & nav_state = nav_state_.begin();
        EXPECT_NO_THROW(localizer.internal_update_rt(cycle, nav_state));
        EXPECT_NO_THROW(localizer.internal_update(cycle, nav_state));
        EXPECT_NO_THROW(maps.internal_update(cycle, nav_state));
        EXPECT_NO_THROW(planner.internal_update(cycle, nav_state));
        EXPECT_NO_THROW(controller.internal_update_rt(cycle, nav_state));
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

TEST_F(CoreMethodTest, IntermittentFailuresDoNotAffectGoodCycles)
{
  auto & component = node();
  TestPlanner planner;
  easynav::testing::initialize(planner, component, "flaky");
  planner.flaky = true;
  LogCapture log;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_NO_THROW(planner.internal_update(cycle, nav_state_.begin()));
    }, 6);
  EXPECT_EQ(planner.updates, 6);
  // The good ones count on what the good one before left in the navigation state.
  ASSERT_TRUE(now_has("ok"));
  EXPECT_EQ(now_in_state<int>("ok"), 3);
}

TEST_F(CoreMethodTest, WhatFailedIsToldWithTheNameOfThePlugin)
{
  auto & component = node();
  TestLocalizer localizer;
  TestMapsManager maps;
  TestPlanner planner;
  TestController controller;
  easynav::testing::initialize(localizer, component, "amcl");
  easynav::testing::initialize(maps, component, "costmap");
  easynav::testing::initialize(planner, component, "astar");
  easynav::testing::initialize(controller, component, "mpc");
  // (A message of each kind may have gone out less than a second ago, in another test: they
  // are held back by the clock of the machine, which no test sets.)
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  LogCapture log;
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    localizer.does = maps.does = planner.does = controller.does = does;
    // Twice: the second time, less than a second later, nothing is said.
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        NavState & nav_state = nav_state_.begin();
        localizer.internal_update_rt(cycle, nav_state);
        localizer.internal_update(cycle, nav_state);
        maps.internal_update(cycle, nav_state);
        planner.internal_update(cycle, nav_state);
        controller.internal_update_rt(cycle, nav_state);
      }, 2);
  }
  for (const char * said : {
    "Exception in update_rt() of localizer [amcl]: update_rt failed",
    "Exception in update() of localizer [amcl]: update failed",
    "Exception in update() of maps manager [costmap]: update failed",
    "Exception in update() of planner [astar]: update failed",
    "Exception in update_rt() of controller [mpc]: update_rt failed",
    "Unknown exception in update_rt() of localizer [amcl]",
    "Unknown exception in update() of localizer [amcl]",
    "Unknown exception in update() of maps manager [costmap]",
    "Unknown exception in update() of planner [astar]",
    "Unknown exception in update_rt() of controller [mpc]"})
  {
    EXPECT_EQ(log.count({said}, "ERROR"), 1u) << said;
  }
}

// ─── The planner leaves its path in the navigation state ─────────────────────────────────────

TEST_F(CoreMethodTest, APlannerLeavesItsPathInTheNavigationState)
{
  auto & component = node();
  TestPlanner planner;
  easynav::testing::initialize(planner, component, "planner");
  const auto update = [&] {
      in_cycles(
        component, [&](crom::Cycle & cycle) {
          planner.internal_update(cycle, nav_state_.begin());
        });
    };
  update();
  EXPECT_FALSE(now_has("path")) << "a planner that gives nothing: the base invents no path";

  Path three;
  three.header.frame_id = "map";
  three.poses.resize(3);
  three.poses[2].pose.position.x = 2.5;
  planner.gives = three;
  update();
  ASSERT_TRUE(now_has("path"));
  EXPECT_EQ(now_in_state<Path>("path"), three);
  // It is written as the node of the planner: nobody else writes it.
  EXPECT_THROW(outside_.set("path", Path()), std::runtime_error);

  // An update that gives nothing leaves what there was: dropping it is up to the node.
  planner.gives.reset();
  update();
  EXPECT_EQ(now_in_state<Path>("path").poses.size(), 3u);

  // A longer one, an empty one: each replaces the one before, whole.
  Path five = three;
  five.poses.resize(5);
  planner.gives = five;
  update();
  EXPECT_EQ(now_in_state<Path>("path").poses.size(), 5u);
  planner.gives = Path();
  update();
  EXPECT_TRUE(now_in_state<Path>("path").poses.empty());
  EXPECT_EQ(now_in_state<Path>("path").header.frame_id, "");

  // What it left before failing is there (as in EasyNav), and it goes on afterwards.
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    planner.does = does;
    planner.gives = three;
    LogCapture log;
    update();
    EXPECT_EQ(now_in_state<Path>("path").poses.size(), 3u);
    planner.does = Does::WORK;
    planner.gives = five;
    update();
    EXPECT_EQ(now_in_state<Path>("path").poses.size(), 5u);
  }
}

TEST_F(CoreMethodTest, AViewThatReadThePathKeepsItStillWhileThePlannerGoesOn)
{
  auto & component = node();
  TestPlanner planner;
  easynav::testing::initialize(planner, component, "planner");
  Path path;
  path.poses.resize(2);
  planner.gives = path;
  in_cycles(
    component, [&](crom::Cycle & cycle) {planner.internal_update(cycle, nav_state_.begin());});
  const Path & read = now_in_state<Path>("path");
  ASSERT_EQ(read.poses.size(), 2u);
  // The controller holds it for its whole cycle; the planner publishes others meanwhile.
  for (const std::size_t poses : {7u, 1u, 30u}) {
    path.poses.resize(poses);
    planner.gives = path;
    in_cycles(
      component, [&](crom::Cycle & cycle) {planner.internal_update(cycle, nav_state_.begin());});
    EXPECT_EQ(read.poses.size(), 2u);
    EXPECT_EQ(outside_.get<Path>("path").poses.size(), 2u);
  }
  EXPECT_EQ(now_in_state<Path>("path").poses.size(), 30u);
}

// ─── The controller stops the robot when it has no command ───────────────────────────────────

TEST_F(CoreMethodTest, NoCollisionCheckerParameters)
{
  auto & component = node();
  TestController controller;
  easynav::testing::initialize(controller, component, "controller");
  for (const auto & name : component.param_names()) {
    EXPECT_EQ(name.find("colision_checker"), std::string::npos) << name;
  }
}

TEST_F(CoreMethodTest, TheControllerCommandIsNotAltered)
{
  // Even configured as when the controller braked before obstacles: that is the recovery
  // system's job now.
  auto & component = node(
    Parameters().set("colision_checker.active", true).set("colision_checker.robot_radius", 0.3));
  TestController controller;
  easynav::testing::initialize(controller, component, "controller");
  controller.speed = 0.5;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      controller.internal_update_rt(cycle, nav_state_.begin_rt());
      const auto & cmd = now_in_state<TwistStamped>("cmd_vel");
      EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.5);
      EXPECT_EQ(cmd.header.frame_id, "plugin");
      EXPECT_EQ(easynav::to_time(cmd.header.stamp), cycle.now());
    }, 3);
  // It is written as the node of the controller.
  EXPECT_THROW(outside_.set("cmd_vel", TwistStamped()), std::runtime_error);
}

TEST_F(CoreMethodTest, AControllerThatFailsStopsTheRobot)
{
  easynav::TFInfo frames;
  frames.robot_frame = "base";
  easynav::set_tf_info(frames);
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    auto & component = node();
    TestController controller;
    easynav::testing::initialize(controller, component, "controller");
    controller.does = does;
    LogCapture log;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        // The command it left before failing is not the one that stays: a stop.
        controller.internal_update_rt(cycle, nav_state_.begin_rt());
        ASSERT_TRUE(now_has("cmd_vel"));
        const auto & cmd = now_in_state<TwistStamped>("cmd_vel");
        EXPECT_EQ(cmd.twist, crom::geometry_msgs::msg::Twist());
        EXPECT_EQ(cmd.header.frame_id, "base");
        EXPECT_EQ(easynav::to_time(cmd.header.stamp), cycle.now());
      }, 2);
  }
}

TEST_F(CoreMethodTest, AControllerThatFailsBeforeAnyCommandStopsTheRobotToo)
{
  // Nothing in the state yet: the stop is the first command there is.
  auto & component = node();
  TestController controller;
  easynav::testing::initialize(controller, component, "controller");
  controller.fail_every = 1;
  LogCapture log;
  EXPECT_FALSE(now_has("cmd_vel"));
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      controller.internal_update_rt(cycle, nav_state_.begin_rt());
    });
  EXPECT_EQ(now_in_state<TwistStamped>("cmd_vel").twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(
    now_in_state<TwistStamped>("cmd_vel").header.frame_id, easynav::get_tf_info().robot_frame);
}

TEST_F(CoreMethodTest, AControllerRecoversInTheCycleAfterAFailure)
{
  auto & component = node();
  TestController controller;
  easynav::testing::initialize(controller, component, "controller");
  controller.fail_every = 3;
  LogCapture log;
  std::vector<double> speeds;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      controller.internal_update_rt(cycle, nav_state_.begin_rt());
      speeds.push_back(now_in_state<TwistStamped>("cmd_vel").twist.linear.x);
    }, 7);
  EXPECT_EQ(speeds, (std::vector<double>{0.4, 0.4, 0.0, 0.4, 0.4, 0.0, 0.4}));
}

TEST_F(CoreMethodTest, AControllerThatGivesNothingLeavesTheStateAsItWas)
{
  auto & component = node();
  TestController controller;
  easynav::testing::initialize(controller, component, "controller");
  const auto update = [&] {
      in_cycles(
        component, [&](crom::Cycle & cycle) {
          controller.internal_update_rt(cycle, nav_state_.begin_rt());
        });
    };
  // Nothing before its first command: the base invents none for a plugin that works.
  controller.gives_nothing = true;
  update();
  EXPECT_FALSE(now_has("cmd_vel"));
  controller.gives_nothing = false;
  update();
  const crom::Time first = easynav::to_time(now_in_state<TwistStamped>("cmd_vel").header.stamp);
  // Then nothing again: what there was stays, with its stamp, for whoever checks its age.
  controller.gives_nothing = true;
  update();
  update();
  EXPECT_EQ(easynav::to_time(now_in_state<TwistStamped>("cmd_vel").header.stamp), first);
  EXPECT_DOUBLE_EQ(now_in_state<TwistStamped>("cmd_vel").twist.linear.x, 0.4);
  controller.gives_nothing = false;
  update();
  EXPECT_GT(easynav::to_time(now_in_state<TwistStamped>("cmd_vel").header.stamp), first);
  EXPECT_EQ(controller.updates, 5);
}

// ─── Robot limits ────────────────────────────────────────────────────────────────────────────

TEST_F(CoreMethodTest, WithoutAnOwnerTheRobotLimitsAreTheDefaults)
{
  auto & component = node();
  TestController controller;
  easynav::testing::initialize(controller, component, "controller");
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
  easynav::testing::initialize(controller, component, "controller");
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
  easynav::testing::initialize(controller, component, "controller");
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
  easynav::testing::initialize(controller, component, "controller");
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
  // What a localizer that was there before left in the navigation state.
  nav_state_.main().set("robot_pose", pose_at(1.5, -2.0));
  for (const bool realtime_first : {true, false}) {
    TestLocalizer localizer;
    easynav::testing::initialize(localizer, component, "localizer");
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        if (realtime_first) {
          localizer.internal_update_rt(cycle, nav_state_.begin_rt());
          localizer.internal_update(cycle, nav_state_.begin());
        } else {
          localizer.internal_update(cycle, nav_state_.begin());
          localizer.internal_update_rt(cycle, nav_state_.begin_rt());
        }
      }, 3);
    // Once, whichever of its updates comes first, and before it.
    ASSERT_EQ(localizer.last_known.size(), 1u);
    EXPECT_EQ(localizer.updates_before_last_known, 0);
    EXPECT_TRUE(localizer.last_known_in_cycle) << "it may ask for the time of the cycle";
    EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.position.x, 1.5);
    EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.position.y, -2.0);
    EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.orientation.w, 1.0);
    EXPECT_EQ(localizer.last_known[0].header.frame_id, "map");
    EXPECT_EQ(localizer.updates + localizer.updates_rt, 6);
  }
}

TEST_F(CoreMethodTest, TheLastKnownPoseKeepsItsStampAndItsCovariance)
{
  auto & component = node();
  auto pose = pose_at(3.0, 4.0);
  pose.header.stamp.sec = 12;
  pose.header.stamp.nanosec = 345;
  pose.pose.covariance[0] = 0.25;
  pose.pose.covariance[35] = 0.5;
  nav_state_.main().set("robot_pose", pose);
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "localizer");
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      localizer.internal_update(cycle, nav_state_.begin());
    });
  ASSERT_EQ(localizer.last_known.size(), 1u);
  EXPECT_EQ(localizer.last_known[0].header, pose.header);
  EXPECT_EQ(localizer.last_known[0].pose, pose.pose);
}

TEST_F(CoreMethodTest, EachNewLocalizerGetsTheLastKnownPoseOfThen)
{
  auto & component = node();
  // Each one leaves its pose; the next (after a reconfiguration) starts from it.
  double left_by_the_one_before = 0.0;
  for (const double x : {1.0, 2.0, 3.0}) {
    TestLocalizer localizer;
    easynav::testing::initialize(localizer, component, "localizer");
    localizer.gives_rt = pose_at(x, 0.0);
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        localizer.internal_update_rt(cycle, nav_state_.begin_rt());
        localizer.internal_update(cycle, nav_state_.begin());
      }, 2);
    if (left_by_the_one_before == 0.0) {
      EXPECT_TRUE(localizer.last_known.empty());
    } else {
      ASSERT_EQ(localizer.last_known.size(), 1u);
      EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.position.x, left_by_the_one_before);
    }
    left_by_the_one_before = x;
  }
}

TEST_F(CoreMethodTest, OnAFreshStartThereIsNoLastKnownPose)
{
  auto & component = node();
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "localizer");
  // A pose that appears later (the localizer's own) is not a last known one.
  localizer.gives_rt = pose_at(1.0, 1.0);
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      localizer.internal_update(cycle, nav_state_.begin());
    }, 3);
  EXPECT_TRUE(localizer.last_known.empty());
  EXPECT_EQ(localizer.updates_rt, 3);
  EXPECT_EQ(localizer.updates, 3);
}

TEST_F(CoreMethodTest, LastKnownPosesThatMakeNoSenseAreIgnored)
{
  auto & component = node();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<Odometry> invalid;
  invalid.push_back(pose_at(1.0, 1.0, "odom"));  // Not in the map frame
  invalid.push_back(pose_at(1.0, 1.0, ""));
  invalid.push_back(pose_at(nan, 1.0));
  invalid.push_back(pose_at(1.0, inf));
  invalid.push_back(pose_at(1.0, -inf));
  invalid.push_back(pose_at(1.0, 1.0));
  invalid.back().pose.pose.position.z = nan;
  invalid.push_back(pose_at(1.0, 1.0));
  invalid.back().pose.pose.orientation.w = 0.0;  // No rotation at all
  invalid.push_back(pose_at(1.0, 1.0));
  invalid.back().pose.pose.orientation.z = nan;
  invalid.push_back(pose_at(1.0, 1.0));
  invalid.back().pose.pose.orientation.w = inf;
  for (const auto & pose : invalid) {
    EXPECT_FALSE(easynav::LocalizerMethodBase::is_valid_pose(pose));
    TestLocalizer localizer;
    easynav::testing::initialize(localizer, component, "localizer");
    nav_state_.main().set("robot_pose", pose);
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      });
    EXPECT_TRUE(localizer.last_known.empty());
    EXPECT_EQ(localizer.updates_rt, 1) << "and it runs all the same";
  }
}

TEST_F(CoreMethodTest, NonZeroQuaternionWithZeroWIsValid)
{
  auto & component = node();
  // Half a turn about any axis has w = 0 and is a rotation.
  for (const int axis : {0, 1, 2}) {
    auto turned = pose_at(1.0, 1.0);
    auto & q = turned.pose.pose.orientation;
    q.w = 0.0;
    *std::vector<double *>{&q.x, &q.y, &q.z}[axis] = 1.0;
    EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(turned));
    TestLocalizer localizer;
    easynav::testing::initialize(localizer, component, "localizer");
    nav_state_.main().set("robot_pose", turned);
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      });
    EXPECT_EQ(localizer.last_known.size(), 1u);
  }
}

TEST_F(CoreMethodTest, AValidPoseIsInTheMapFrameOfNow)
{
  EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose_at(0.0, 0.0)));
  EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose_at(-1e9, 1e9)));
  easynav::TFInfo frames;
  frames.tf_prefix = "r1";
  easynav::set_tf_info(frames);
  EXPECT_FALSE(easynav::LocalizerMethodBase::is_valid_pose(pose_at(0.0, 0.0)));
  EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose_at(0.0, 0.0, "r1/map")));
}

TEST_F(CoreMethodTest, ALastKnownPoseOfAnotherTypeIsToldAndIgnored)
{
  auto & component = node();
  // Somebody left something else under the name: the localizer runs all the same.
  nav_state_.main().set("robot_pose", std::string("somewhere"));
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "amcl");
  LogCapture log;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_NO_THROW(localizer.internal_update(cycle, nav_state_.begin()));
    }, 2);
  EXPECT_TRUE(localizer.last_known.empty());
  EXPECT_EQ(localizer.updates, 2);
  EXPECT_EQ(log.count({"Localizer [amcl] could not reuse the last known pose: Type mismatch"}), 1u);
}

TEST_F(CoreMethodTest, AHookThatThrowsDoesNotStopTheLocalizer)
{
  auto & component = node();
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "amcl");
  localizer.throw_on_last_known_pose = true;
  nav_state_.main().set("robot_pose", pose_at(1.0, 1.0));
  LogCapture log;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_NO_THROW(localizer.internal_update_rt(cycle, nav_state_.begin_rt()));
      EXPECT_FALSE(easynav::in_cycle());
    }, 2);
  EXPECT_EQ(localizer.last_known.size(), 1u) << "not tried again";
  EXPECT_EQ(localizer.updates_rt, 2);
  EXPECT_EQ(
    log.count({"Localizer [amcl] could not reuse the last known pose: no use for it"}), 1u);
}

TEST_F(CoreMethodTest, NoUpdateRunsBeforeTheLastKnownPoseHookFinishes)
{
  // The real-time loop and the other run at once: whichever comes second waits for the hook.
  nav_state_.main().set("robot_pose", pose_at(1.0, 1.0));
  for (int round = 0; round < 5; ++round) {
    auto & rt_component = node();
    auto & other_component = node();
    TestLocalizer localizer;
    localizer.last_known_takes = std::chrono::milliseconds(50);
    easynav::testing::initialize(localizer, rt_component, "localizer");
    std::thread other([&] {
        in_cycles(
          other_component, [&](crom::Cycle & cycle) {
            localizer.internal_update(cycle, nav_state_.begin());
          });
      });
    in_cycles(
      rt_component, [&](crom::Cycle & cycle) {
        localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      });
    other.join();
    EXPECT_EQ(localizer.last_known.size(), 1u) << "round " << round;
    EXPECT_EQ(localizer.updates + localizer.updates_rt, 2) << "round " << round;
    EXPECT_FALSE(localizer.updated_before_last_known_done) << "round " << round;
  }
}

// ─── The localizer leaves its pose in the navigation state ───────────────────────────────────

TEST_F(CoreMethodTest, AnUpdateLeavesItsPoseInTheNavigationState)
{
  auto & component = node();
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "localizer");
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      localizer.internal_update(cycle, nav_state_.begin());
    });
  EXPECT_FALSE(now_has("robot_pose")) << "a localizer that gives nothing: no pose is invented";

  localizer.gives_rt = pose_at(1.0, 0.0);
  localizer.gives = pose_at(2.0, 0.0);
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      // Each of its updates writes as the same node: the last one is the pose.
      localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      EXPECT_DOUBLE_EQ(now_in_state<Odometry>("robot_pose").pose.pose.position.x, 1.0);
      localizer.internal_update(cycle, nav_state_.begin());
      EXPECT_DOUBLE_EQ(now_in_state<Odometry>("robot_pose").pose.pose.position.x, 2.0);
    }, 2);
  EXPECT_THROW(outside_.set("robot_pose", pose_at(9.0, 9.0)), std::runtime_error);

  // An update that gives nothing leaves the pose there was.
  localizer.gives_rt.reset();
  localizer.gives.reset();
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      localizer.internal_update_rt(cycle, nav_state_.begin_rt());
    });
  EXPECT_DOUBLE_EQ(now_in_state<Odometry>("robot_pose").pose.pose.position.x, 2.0);

  // What it left before failing is there (as in EasyNav), and it goes on afterwards.
  double x = 3.0;
  for (const Does does : {Does::THROW_STD, Does::THROW_OTHER}) {
    localizer.does = does;
    localizer.gives_rt = pose_at(x, 0.0);
    LogCapture log;
    in_cycles(
      component, [&](crom::Cycle & cycle) {
        localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      });
    EXPECT_DOUBLE_EQ(now_in_state<Odometry>("robot_pose").pose.pose.position.x, x);
    x += 1.0;
  }
  localizer.does = Does::WORK;
  localizer.gives_rt = pose_at(x, 0.0);
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      localizer.internal_update_rt(cycle, nav_state_.begin_rt());
    });
  EXPECT_DOUBLE_EQ(now_in_state<Odometry>("robot_pose").pose.pose.position.x, 5.0);
}

TEST_F(CoreMethodTest, APoseOpenedToOdometryIsWrittenByBoth)
{
  auto & component = node();
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "localizer");
  localizer.gives_rt = pose_at(1.0, 0.0);
  // Where EasyNav is asked to localize with odometry alone, the key has two writers.
  state_.allow_any_writer("robot_pose");
  outside_.set("robot_pose", pose_at(7.0, 0.0));
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_NO_THROW(localizer.internal_update_rt(cycle, nav_state_.begin_rt()));
    });
  EXPECT_DOUBLE_EQ(now_in_state<Odometry>("robot_pose").pose.pose.position.x, 1.0);
  ASSERT_EQ(localizer.last_known.size(), 1u) << "what was there is where it starts from";
  EXPECT_DOUBLE_EQ(localizer.last_known[0].pose.pose.position.x, 7.0);
}

TEST_F(CoreMethodTest, APoseOfAnotherNodeIsNotOverwrittenAndTheLocalizerGoesOn)
{
  auto & component = node();
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, component, "localizer");
  localizer.gives_rt = pose_at(1.0, 0.0);
  // Not opened: the key is of who wrote it first, and writing it is a failure of the plugin.
  outside_.set("robot_pose", pose_at(7.0, 0.0));
  LogCapture log;
  in_cycles(
    component, [&](crom::Cycle & cycle) {
      EXPECT_NO_THROW(localizer.internal_update_rt(cycle, nav_state_.begin_rt()));
    }, 2);
  EXPECT_EQ(localizer.updates_rt, 2);
  EXPECT_DOUBLE_EQ(now_in_state<Odometry>("robot_pose").pose.pose.position.x, 7.0);
}

TEST_F(CoreMethodTest, TheRealTimeAndTheOtherUpdateNeverMixTheirPoses)
{
  // Each in its thread at once, as their cycles run them, with the view of its cycle: who
  // reads sees one whole pose or the other.
  auto & rt_component = node();
  auto & other_component = node();
  TestLocalizer localizer;
  easynav::testing::initialize(localizer, rt_component, "localizer");
  localizer.gives_rt = pose_at(1.0, 10.0);
  localizer.gives = pose_at(2.0, 20.0);
  constexpr int kUpdates = 2000;
  std::atomic<int> wrong {0}, reads {0};
  std::atomic<bool> stop {false};
  std::thread reader([&] {
      NavState mine = state_.view("controller_node");
      while (!stop) {
        mine.begin_cycle();
        if (!mine.has("robot_pose")) {continue;}
        const auto & position = mine.get<Odometry>("robot_pose").pose.pose.position;
        if (position.y != 10.0 * position.x || (position.x != 1.0 && position.x != 2.0)) {
          ++wrong;
        }
        ++reads;
      }
    });
  std::thread other([&] {
      in_cycles(
        other_component, [&](crom::Cycle & cycle) {
          localizer.internal_update(cycle, nav_state_.begin());
        }, kUpdates);
    });
  in_cycles(
    rt_component, [&](crom::Cycle & cycle) {
      localizer.internal_update_rt(cycle, nav_state_.begin_rt());
    }, kUpdates);
  other.join();
  stop = true;
  reader.join();
  EXPECT_EQ(wrong.load(), 0);
  EXPECT_GT(reads.load(), 0);
  EXPECT_EQ(localizer.updates_rt, kUpdates);
  EXPECT_EQ(localizer.updates, kUpdates);
}
