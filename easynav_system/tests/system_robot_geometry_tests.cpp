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
/// \brief The geometry of the robot ("system_node.robot_geometry.*") is set for every plugin
/// when EasyNav is configured.

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using easynav::testing::parameter_text;

class SystemRobotGeometryTest : public SystemTest
{
protected:
  SystemRobotGeometryTest()
  {
    // As left by another EasyNav: must be replaced on configure.
    registry()->set_geometry({9.0, 9.0, 9.0, {}}, {"radius", "inscribed_radius", "height"});
  }

  static easynav::RobotGeometryRegistry * registry()
  {
    return easynav::RobotGeometryRegistry::getInstance();
  }

  // The parameter "robot_geometry.<field>" of the system node, as a command line gives it.
  template<typename T>
  static std::string geometry(const std::string & field, const T & value)
  {
    return "system_node:robot_geometry." + field + ":=" + parameter_text(value);
  }

  // EasyNav made with this geometry: whether it could be configured.
  bool configure(const std::vector<std::string> & given = {}, Plugins plugins = Plugins::DUMMY)
  {
    system_ = std::make_unique<SystemNode>(arguments(given, plugins));
    return easynav::make_transition(*system_, crom::Transition::Configure);
  }

  static bool configured(const std::string & field) {return registry()->is_configured(field);}

  std::unique_ptr<SystemNode> system_;
};

TEST_F(SystemRobotGeometryTest, DefaultsWhenNotConfigured)
{
  ASSERT_TRUE(configure());
  const auto geometry = registry()->get_geometry();
  const easynav::RobotGeometry defaults;
  EXPECT_DOUBLE_EQ(geometry.radius, defaults.radius);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, defaults.radius);
  EXPECT_DOUBLE_EQ(geometry.height, defaults.height);
  EXPECT_FALSE(configured("radius"));
  EXPECT_FALSE(configured("inscribed_radius"));
  EXPECT_FALSE(configured("height"));
}

TEST_F(SystemRobotGeometryTest, ConfiguredGeometryIsShared)
{
  ASSERT_TRUE(
    configure(
      {geometry("radius", 0.7), geometry("inscribed_radius", 0.5), geometry("height", 1.2)}));
  const auto geometry = registry()->get_geometry();
  EXPECT_DOUBLE_EQ(geometry.radius, 0.7);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.5);
  EXPECT_DOUBLE_EQ(geometry.height, 1.2);
  EXPECT_TRUE(configured("radius"));
  EXPECT_TRUE(configured("inscribed_radius"));
  EXPECT_TRUE(configured("height"));
}

TEST_F(SystemRobotGeometryTest, InscribedRadiusDefaultsToTheRadius)
{
  ASSERT_TRUE(configure({geometry("radius", 0.45)}));
  const auto geometry = registry()->get_geometry();
  EXPECT_DOUBLE_EQ(geometry.radius, 0.45);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.45) << "a round robot";
  EXPECT_TRUE(configured("radius"));
  EXPECT_FALSE(configured("inscribed_radius")) << "deprecated inscribed radii still apply";
  EXPECT_FALSE(configured("height"));
}

TEST_F(SystemRobotGeometryTest, ConfiguredToTheDefaultValueCountsAsConfigured)
{
  const easynav::RobotGeometry defaults;
  ASSERT_TRUE(configure({geometry("radius", defaults.radius)}));
  EXPECT_TRUE(configured("radius"));
}

TEST_F(SystemRobotGeometryTest, AReconfigurationUpdatesIt)
{
  // Asked as a recovery system would, before it runs; the recovery manager of the tests
  // asks to restore it when the test says.
  system_ = std::make_unique<SystemNode>(
    arguments(
      {geometry("radius", 0.4), "recovery_node:recovery_manager.freq:=100.0"}, Plugins::TEST));
  auto mine = system_->nav_state().view("test");
  auto seen = system_->nav_state().view("reader");
  const auto changed = [&] {
      return value_of<std::vector<std::string>>(seen, SystemNode::kReconfiguredKey);
    };
  ASSERT_TRUE(
    system_->request_reconfigure(
      {{"system_node", {"robot_geometry.radius", 0.6}},
        {"system_node", {"robot_geometry.height", 0.9}}}, "bigger"));
  Running run(*system_);
  ASSERT_TRUE(until([&] {return changed().size() == 2u;}));
  ASSERT_TRUE(run.wait_for(State::Active));
  auto geometry = registry()->get_geometry();
  EXPECT_DOUBLE_EQ(geometry.radius, 0.6);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.6);
  EXPECT_DOUBLE_EQ(geometry.height, 0.9);
  EXPECT_TRUE(configured("height")) << "changed at runtime";

  mine.set("test.restore", 1);
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.restore_asked");}));
  ASSERT_TRUE(until([&] {return changed().empty();}));
  geometry = registry()->get_geometry();
  EXPECT_DOUBLE_EQ(geometry.radius, 0.4);
  EXPECT_DOUBLE_EQ(geometry.height, easynav::RobotGeometry{}.height);
  EXPECT_FALSE(configured("height"));
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

// Footprint.

TEST_F(SystemRobotGeometryTest, AFootprintIsSharedAndGivesTheRadii)
{
  // 0.8 x 0.4 m, its center 0.1 m ahead of the robot frame.
  ASSERT_TRUE(
    configure(
      {geometry("footprint", std::vector<double>{0.5, 0.2, -0.3, 0.2, -0.3, -0.2, 0.5, -0.2})}));
  const auto geometry = registry()->get_geometry();
  ASSERT_EQ(geometry.footprint.size(), 4u);
  EXPECT_DOUBLE_EQ(geometry.footprint[0].x, 0.5);
  EXPECT_DOUBLE_EQ(geometry.footprint[3].y, -0.2);
  EXPECT_DOUBLE_EQ(geometry.radius, std::hypot(0.5, 0.2)) << "the farthest vertex";
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.2) << "the nearest side";
  EXPECT_TRUE(configured("footprint"));
  EXPECT_FALSE(configured("radius"));
}

TEST_F(SystemRobotGeometryTest, ConfiguredRadiiAreKeptWithAFootprint)
{
  // Planning margins: larger, or even smaller than the footprint (with a warning).
  for (double radius : {0.9, 0.4}) {
    easynav::testing::LogCapture log;
    ASSERT_TRUE(
      configure(
        {geometry(
            "footprint", std::vector<double>{0.4, 0.25, -0.4, 0.25, -0.4, -0.25, 0.4, -0.25}),
          geometry("radius", radius), geometry("inscribed_radius", 0.3)}));
    const auto geometry = registry()->get_geometry();
    EXPECT_DOUBLE_EQ(geometry.radius, radius);
    EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.3);
    EXPECT_EQ(geometry.footprint.size(), 4u);
    EXPECT_EQ(
      log.count({"does not contain robot_geometry.footprint"}), radius < 0.45 ? 1u : 0u) << radius;
  }
}

TEST_F(SystemRobotGeometryTest, WithoutAFootprintTheRobotIsRound)
{
  ASSERT_TRUE(configure({geometry("radius", 0.45)}));
  EXPECT_TRUE(registry()->get_geometry().footprint.empty());
  EXPECT_FALSE(configured("footprint"));
}

TEST_F(SystemRobotGeometryTest, AnInvalidFootprintFailsToConfigure)
{
  for (const auto & footprint : std::vector<std::vector<double>>{
    {0.4, 0.2, -0.4, 0.2, -0.4},                          // odd
    {0.4, 0.2, -0.4, 0.2},                                // 2 vertices
    {0.4, 0.2, -0.4, std::nan(""), -0.4, -0.2},           // not finite
    {0.4, 0.2, -0.4, 0.2, -0.4, std::numeric_limits<double>::infinity()}})
  {
    easynav::testing::LogCapture log;
    EXPECT_FALSE(configure({geometry("footprint", footprint)})) << footprint.size() << " values";
    EXPECT_EQ(system_->state(), State::Unconfigured);
    EXPECT_EQ(system_->controller_node().state(), State::Unconfigured) << "nobody half way";
    EXPECT_EQ(log.count({"Invalid parameter: robot_geometry.footprint"}, "ERROR"), 1u);
  }
}
