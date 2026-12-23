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
/// \brief The frames given to the system are those every node of EasyNav works with.

#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/TFInfo.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace easynav_system_tests;  // NOLINT(build/namespaces)

class SystemTFInfoTest : public SystemTest
{
protected:
  // EasyNav configured with these frames, given to the system node alone.
  static easynav::TFInfo configured_with(const std::string & tf_prefix)
  {
    SystemNode system(
      arguments(
        {"system_node:tf_prefix:=\"" + tf_prefix + "\"", "system_node:robot_frame:=my_base",
          "system_node:robot_footprint_frame:=my_footprint", "system_node:odom_frame:=my_odom",
          "system_node:map_frame:=my_map", "system_node:world_frame:=my_earth"}));
    EXPECT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
    EXPECT_EQ(system.controller_node().state(), crom::State::Inactive);
    return easynav::get_tf_info();
  }
};

TEST_F(SystemTFInfoTest, SystemNodePropagatesFrameParametersNoNS)
{
  const easynav::TFInfo actual = configured_with("");
  EXPECT_EQ(actual.tf_prefix, "");
  EXPECT_EQ(actual.robot_frame, "my_base");
  EXPECT_EQ(actual.robot_footprint_frame, "my_footprint");
  EXPECT_EQ(actual.odom_frame, "my_odom");
  EXPECT_EQ(actual.map_frame, "my_map");
  EXPECT_EQ(actual.world_frame, "my_earth");
}

TEST_F(SystemTFInfoTest, SystemNodePropagatesFrameParametersWithNS)
{
  const easynav::TFInfo actual = configured_with("robot1");
  EXPECT_EQ(actual.tf_prefix, "robot1");
  EXPECT_EQ(actual.robot_frame, "robot1/my_base");
  EXPECT_EQ(actual.robot_footprint_frame, "robot1/my_footprint");
  EXPECT_EQ(actual.odom_frame, "robot1/my_odom");
  EXPECT_EQ(actual.map_frame, "robot1/my_map");
  EXPECT_EQ(actual.world_frame, "robot1/my_earth");
}

TEST_F(SystemTFInfoTest, ThePluginsStampWhatTheyLeaveWithThoseFrames)
{
  // The localizer and the planner of the tests leave their pose and their path in the map.
  SystemNode system(
    arguments({"system_node:tf_prefix:=r2", "system_node:map_frame:=my_map"}, Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  const auto result = system.run(30);
  ASSERT_TRUE(result.ok) << result.reason;
  ASSERT_TRUE(seen.has("robot_pose"));
  EXPECT_EQ(seen.get<Odometry>("robot_pose").header.frame_id, "r2/my_map");
  ASSERT_TRUE(seen.has("cmd_vel"));
  EXPECT_EQ(seen.get<TwistStamped>("cmd_vel").header.frame_id, "r2/base_link");
}
