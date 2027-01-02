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
/// \brief Tests for get_robot_geometry(): the system's geometry and deprecated parameters.

#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"

using easynav::RobotGeometry;
using easynav::testing::Parameters;

class RobotGeometryTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(RobotGeometry{});
  }

  // A component of the test, with the parameters it is given.
  static crom::Component node(const Parameters & parameters = Parameters())
  {
    return crom::Component("robot_geometry_test_node", "/", parameters.arguments());
  }

  static void system_geometry(
    double radius, double inscribed, double height, const std::set<std::string> & configured)
  {
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(
      RobotGeometry{radius, inscribed, height}, configured);
  }

  easynav::testing::Domain domain_;
  const easynav::LegacyRobotGeometryNames legacy_ {
    "plugin.robot_radius", "plugin.inscribed_radius", "plugin.robot_height"};
};

TEST_F(RobotGeometryTest, DefaultsWithoutAnyConfiguration)
{
  auto n = node();
  const auto geometry = easynav::get_robot_geometry(n, legacy_);
  const RobotGeometry defaults;
  EXPECT_DOUBLE_EQ(geometry.radius, defaults.radius);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, defaults.inscribed_radius);
  EXPECT_DOUBLE_EQ(geometry.height, defaults.height);
  EXPECT_EQ(n.param_values().count("plugin.robot_radius"), 0u) << "not configured: not declared";
}

TEST_F(RobotGeometryTest, UsesTheSystemGeometry)
{
  system_geometry(0.7, 0.5, 1.2, {"radius", "inscribed_radius", "height"});
  auto n = node();
  const auto geometry = easynav::get_robot_geometry(n);
  EXPECT_DOUBLE_EQ(geometry.radius, 0.7);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.5);
  EXPECT_DOUBLE_EQ(geometry.height, 1.2);
}

TEST_F(RobotGeometryTest, DeprecatedParametersApplyWhenNotConfigured)
{
  auto n = node(Parameters().set("plugin.robot_radius", 0.25).set("plugin.inscribed_radius",
    0.2).set("plugin.robot_height", 0.4));
  const auto geometry = easynav::get_robot_geometry(n, legacy_);
  EXPECT_DOUBLE_EQ(geometry.radius, 0.25);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.2);
  EXPECT_DOUBLE_EQ(geometry.height, 0.4);
}

TEST_F(RobotGeometryTest, ConfiguredGeometryTakesPrecedence)
{
  system_geometry(0.7, 0.5, 1.2, {"radius", "inscribed_radius", "height"});
  auto n = node(Parameters().set("plugin.robot_radius", 0.25).set("plugin.inscribed_radius",
    0.2).set("plugin.robot_height", 0.4));
  const auto geometry = easynav::get_robot_geometry(n, legacy_);
  EXPECT_DOUBLE_EQ(geometry.radius, 0.7);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.5);
  EXPECT_DOUBLE_EQ(geometry.height, 1.2);
}

TEST_F(RobotGeometryTest, PrecedenceIsPerField)
{
  system_geometry(0.7, 0.7, 0.5, {"radius"});
  auto n = node(Parameters().set("plugin.robot_radius", 0.25).set("plugin.robot_height", 0.4));
  const auto geometry = easynav::get_robot_geometry(n, legacy_);
  EXPECT_DOUBLE_EQ(geometry.radius, 0.7) << "configured";
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.7) << "neither configured nor deprecated";
  EXPECT_DOUBLE_EQ(geometry.height, 0.4) << "deprecated, not configured";
}

TEST_F(RobotGeometryTest, OnlyTheListedNamesCount)
{
  auto n = node(Parameters().set("plugin.robot_radius", 0.25).set("other.robot_radius", 0.1));
  EXPECT_DOUBLE_EQ(easynav::get_robot_geometry(n).radius, 0.3) << "no legacy names";
  EXPECT_DOUBLE_EQ(
    easynav::get_robot_geometry(n, {"other.robot_radius", "", ""}).radius, 0.1);
  EXPECT_DOUBLE_EQ(easynav::get_robot_geometry(n, legacy_).radius, 0.25);
}

TEST_F(RobotGeometryTest, ADeprecatedParameterChangedLaterIsFollowed)
{
  auto n = node(Parameters().set("plugin.robot_radius", 0.25));
  EXPECT_DOUBLE_EQ(easynav::get_robot_geometry(n, legacy_).radius, 0.25);
  // Declared again by whoever changes it: the same parameter.
  n.param("plugin.robot_radius", 0.0).set(0.35);
  EXPECT_DOUBLE_EQ(easynav::get_robot_geometry(n, legacy_).radius, 0.35);
}

TEST_F(RobotGeometryTest, RepeatedCallsAreStable)
{
  auto n = node(Parameters().set("plugin.robot_radius", 0.25));
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(easynav::get_robot_geometry(n, legacy_).radius, 0.25) << i;
  }
}

TEST_F(RobotGeometryTest, FollowsChangesOfTheSystemGeometry)
{
  auto n = node(Parameters().set("plugin.robot_radius", 0.25));
  EXPECT_DOUBLE_EQ(easynav::get_robot_geometry(n, legacy_).radius, 0.25);
  system_geometry(0.4, 0.4, 0.5, {"radius"});
  EXPECT_DOUBLE_EQ(easynav::get_robot_geometry(n, legacy_).radius, 0.4);
}

// ─── Deprecation warnings ────────────────────────────────────────────────────────────────────

using easynav::testing::LogCapture;

TEST_F(RobotGeometryTest, WarnsWhenADeprecatedParameterApplies)
{
  LogCapture log;
  auto n = node(Parameters().set("plugin.robot_radius", 0.25).set("plugin.robot_height", 0.4));
  easynav::get_robot_geometry(n, legacy_);

  EXPECT_EQ(
    log.count(
      {"'plugin.robot_radius' is deprecated", "configure 'system_node.robot_geometry.radius'",
        "stop working soon"}), 1u);
  EXPECT_EQ(
    log.count(
      {"'plugin.robot_height' is deprecated", "configure 'system_node.robot_geometry.height'"}),
    1u);
  EXPECT_EQ(log.count({"inscribed_radius"}), 0u) << "not configured: no warning";
}

TEST_F(RobotGeometryTest, WarnsWhenADeprecatedParameterIsIgnored)
{
  system_geometry(0.7, 0.7, 0.5, {"radius"});
  LogCapture log;
  auto n = node(Parameters().set("plugin.robot_radius", 0.25).set("plugin.robot_height", 0.4));
  easynav::get_robot_geometry(n, legacy_);

  EXPECT_EQ(
    log.count(
      {"'plugin.robot_radius' is deprecated and ignored",
        "'system_node.robot_geometry.radius' takes precedence"}), 1u);
  EXPECT_EQ(log.count({"'plugin.robot_radius' is deprecated: configure"}), 0u);
  EXPECT_EQ(
    log.count({"'plugin.robot_height' is deprecated: configure"}), 1u) << "height applies";
}

TEST_F(RobotGeometryTest, NoWarningWithoutDeprecatedParameters)
{
  LogCapture log;
  auto n = node();
  easynav::get_robot_geometry(n, legacy_);
  system_geometry(0.7, 0.5, 1.2, {"radius", "inscribed_radius", "height"});
  easynav::get_robot_geometry(n, legacy_);
  EXPECT_EQ(log.count({"deprecated"}), 0u);
}

TEST_F(RobotGeometryTest, WarnsOnEveryRead)
{
  // Each component that reads it (e.g. after a reconfiguration) reminds it.
  LogCapture log;
  auto n = node(Parameters().set("plugin.robot_radius", 0.25));
  easynav::get_robot_geometry(n, legacy_);
  easynav::get_robot_geometry(n, legacy_);
  EXPECT_EQ(log.count({"'plugin.robot_radius' is deprecated"}), 2u);
}

TEST_F(RobotGeometryTest, WarningsAreWarnings)
{
  LogCapture log;
  auto n = node(Parameters().set("plugin.robot_radius", 0.25));
  easynav::get_robot_geometry(n, legacy_);
  EXPECT_EQ(log.count({"is deprecated"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"is deprecated"}, ""), 1u) << "only as a warning";
}

// Footprint helpers.

TEST(FootprintTest, RadiiOfARectangle)
{
  const std::vector<easynav::FootprintPoint> rect {{0.4, 0.2}, {-0.4, 0.2}, {-0.4, -0.2},
    {0.4, -0.2}};
  EXPECT_DOUBLE_EQ(easynav::footprint_radius(rect), std::hypot(0.4, 0.2));
  EXPECT_DOUBLE_EQ(easynav::footprint_inscribed_radius(rect), 0.2);
}

TEST(FootprintTest, InsideOutsideAndDistanceToTheBorder)
{
  // Clockwise or counterclockwise, the same.
  for (const auto & rect : std::vector<std::vector<easynav::FootprintPoint>>{
    {{0.4, 0.2}, {-0.4, 0.2}, {-0.4, -0.2}, {0.4, -0.2}},
    {{0.4, -0.2}, {-0.4, -0.2}, {-0.4, 0.2}, {0.4, 0.2}}})
  {
    EXPECT_TRUE(easynav::footprint_contains(rect, 0.0, 0.0));
    EXPECT_TRUE(easynav::footprint_contains(rect, 0.39, 0.19));
    EXPECT_FALSE(easynav::footprint_contains(rect, 0.41, 0.0));
    EXPECT_FALSE(easynav::footprint_contains(rect, 0.0, -0.21));
    EXPECT_NEAR(easynav::footprint_border_distance(rect, 0.0, 0.0), 0.2, 1e-12);
    EXPECT_NEAR(easynav::footprint_border_distance(rect, 0.7, 0.0), 0.3, 1e-12);
    EXPECT_NEAR(easynav::footprint_border_distance(rect, 0.7, 0.6), 0.5, 1e-12) << "corner";
  }
}

TEST(FootprintTest, ANonConvexFootprint)
{
  // An L: the notch is outside.
  const std::vector<easynav::FootprintPoint> l {{0.5, -0.2}, {0.5, 0.0}, {0.0, 0.0},
    {0.0, 0.4}, {-0.3, 0.4}, {-0.3, -0.2}};
  EXPECT_TRUE(easynav::footprint_contains(l, 0.3, -0.1));
  EXPECT_FALSE(easynav::footprint_contains(l, 0.3, 0.2));
  EXPECT_TRUE(easynav::footprint_contains(l, -0.1, 0.3));
  EXPECT_NEAR(easynav::footprint_border_distance(l, 0.3, 0.2), 0.2, 1e-12);
}

TEST(FootprintTest, RobotFrameOutsideTheFootprintHasNoInscribedCircle)
{
  const std::vector<easynav::FootprintPoint> ahead {{1.0, 0.2}, {0.5, 0.2}, {0.5, -0.2},
    {1.0, -0.2}};
  EXPECT_DOUBLE_EQ(easynav::footprint_inscribed_radius(ahead), 0.0);
  EXPECT_DOUBLE_EQ(easynav::footprint_inscribed_radius({}), 0.0);
}

TEST(FootprintTest, ASegmentHitsTheFootprintIfItEntersOrStartsInIt)
{
  const std::vector<easynav::FootprintPoint> rect {{0.4, 0.2}, {-0.4, 0.2}, {-0.4, -0.2},
    {0.4, -0.2}};
  EXPECT_TRUE(easynav::footprint_segment_hits(rect, 1.0, 0.0, 0.3, 0.0)) << "ends inside";
  EXPECT_TRUE(easynav::footprint_segment_hits(rect, 0.0, 0.0, 1.0, 0.0)) << "starts inside";
  EXPECT_TRUE(easynav::footprint_segment_hits(rect, 0.0, 1.0, 0.0, -1.0)) << "crosses it";
  EXPECT_FALSE(easynav::footprint_segment_hits(rect, 1.0, 0.0, 0.5, 0.0)) << "stops short";
  EXPECT_FALSE(easynav::footprint_segment_hits(rect, 1.0, 0.3, -1.0, 0.3)) << "passes beside";
  // Beside a circle of the same radius it would hit: the footprint is narrower
  EXPECT_FALSE(easynav::footprint_segment_hits(rect, 0.0, 0.4, 0.0, 0.25));
  EXPECT_FALSE(easynav::footprint_segment_hits({}, 0.0, 0.0, 1.0, 0.0)) << "no footprint";
}

TEST(FootprintTest, ASegmentThroughTheNotchOfANonConvexFootprintMissesIt)
{
  const std::vector<easynav::FootprintPoint> l {{0.5, -0.2}, {0.5, 0.0}, {0.0, 0.0},
    {0.0, 0.4}, {-0.3, 0.4}, {-0.3, -0.2}};
  EXPECT_FALSE(easynav::footprint_segment_hits(l, 0.4, 0.5, 0.4, 0.1));
  EXPECT_TRUE(easynav::footprint_segment_hits(l, 0.4, 0.5, 0.4, -0.1));
}

TEST(FootprintTest, TheReachAlongXDependsOnTheSide)
{
  // A wedge: longer at y = 0 than at its sides.
  const std::vector<easynav::FootprintPoint> wedge {{0.6, 0.0}, {0.2, 0.2}, {-0.3, 0.2},
    {-0.3, -0.2}, {0.2, -0.2}};
  EXPECT_NEAR(easynav::footprint_reach_along_x(wedge, 0.0, 1), 0.6, 1e-12);
  EXPECT_NEAR(easynav::footprint_reach_along_x(wedge, 0.1, 1), 0.4, 1e-12);
  EXPECT_NEAR(easynav::footprint_reach_along_x(wedge, 0.2, 1), 0.2, 1e-12) << "an edge along x";
  EXPECT_NEAR(easynav::footprint_reach_along_x(wedge, 0.1, -1), 0.3, 1e-12) << "behind";
  EXPECT_TRUE(std::isnan(easynav::footprint_reach_along_x(wedge, 0.25, 1))) << "not that wide";
  EXPECT_TRUE(std::isnan(easynav::footprint_reach_along_x({}, 0.0, 1)));
}

TEST(FootprintTest, TheHeightBandOfAnObstacle)
{
  const auto band = easynav::obstacle_band(0.5, 0.1);
  EXPECT_DOUBLE_EQ(band.min, 0.1);
  EXPECT_DOUBLE_EQ(band.max, 0.5 + easynav::kHeightHeadroom);
  EXPECT_TRUE(band.valid());
  EXPECT_TRUE(band.contains(0.1));
  EXPECT_TRUE(band.contains(band.max));
  EXPECT_FALSE(band.contains(0.09));
  EXPECT_FALSE(band.contains(band.max + 1e-9));
  EXPECT_FALSE(easynav::obstacle_band(0.5, 0.6).valid()) << "nothing in between";
  EXPECT_FALSE(easynav::obstacle_band(0.5, std::nan("")).valid());
  EXPECT_TRUE(easynav::obstacle_band(0.5, -1.0).valid()) << "below the floor is allowed";
}

TEST(FootprintTest, TheClearanceIsTheFreeSpaceToTheOutline)
{
  const easynav::RobotGeometry round(0.3, 0.3, 0.5);
  EXPECT_NEAR(easynav::robot_clearance(round, 0.5, 0.0), 0.2, 1e-12);
  EXPECT_NEAR(easynav::robot_clearance(round, 0.0, -0.4), 0.1, 1e-12);
  EXPECT_EQ(easynav::robot_clearance(round, 0.3, 0.0), 0.0) << "on the circle";
  EXPECT_EQ(easynav::robot_clearance(round, 0.1, 0.1), 0.0) << "inside";

  // A long, narrow robot: its polygon, not its circle (0.41)
  const easynav::RobotGeometry longr(
    0.41, 0.155, 0.5, {{0.37, 0.155}, {0.37, -0.155}, {-0.33, -0.155}, {-0.33, 0.155}});
  EXPECT_NEAR(easynav::robot_clearance(longr, 0.0, 0.3), 0.145, 1e-12) << "beside the body";
  EXPECT_NEAR(easynav::robot_clearance(longr, 0.42, 0.0), 0.05, 1e-12) << "ahead";
  EXPECT_NEAR(easynav::robot_clearance(longr, 0.40, 0.195), 0.05, 1e-12) << "past a corner";
  EXPECT_EQ(easynav::robot_clearance(longr, 0.2, 0.1), 0.0) << "under it";
}
