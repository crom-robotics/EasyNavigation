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

#include <string>

#include "gtest/gtest.h"

#include "easynav_common/TFInfo.hpp"

TEST(TFInfoTest, DefaultsFollowRep105)
{
  easynav::set_tf_info(easynav::TFInfo());
  const auto info = easynav::get_tf_info();
  EXPECT_EQ(info.map_frame, "map");
  EXPECT_EQ(info.odom_frame, "odom");
  EXPECT_EQ(info.robot_frame, "base_link");
  EXPECT_EQ(info.robot_footprint_frame, "base_footprint");
  EXPECT_EQ(info.world_frame, "earth");
}

TEST(TFInfoTest, ThePrefixGoesInFrontOfEveryFrame)
{
  easynav::TFInfo info;
  info.tf_prefix = "robot1";
  info.robot_frame = "base";
  easynav::set_tf_info(info);
  const auto set = easynav::get_tf_info();
  EXPECT_EQ(set.map_frame, "robot1/map");
  EXPECT_EQ(set.odom_frame, "robot1/odom");
  EXPECT_EQ(set.robot_frame, "robot1/base");
  EXPECT_EQ(set.robot_footprint_frame, "robot1/base_footprint");
  EXPECT_EQ(set.world_frame, "robot1/earth");
  // Set again from what was configured, not from what was stored: no prefix twice.
  easynav::set_tf_info(info);
  EXPECT_EQ(easynav::get_tf_info().map_frame, "robot1/map");
  easynav::set_tf_info(easynav::TFInfo());
  EXPECT_EQ(easynav::get_tf_info().map_frame, "map");
}

TEST(TFInfoTest, ReadInPlaceWithoutACopy)
{
  // Written only in transitions, when no step of any loop runs (CROM D-87): read in place,
  // also in real time, without a lock or a copy of the names.
  const easynav::TFInfo & first = easynav::get_tf_info();
  EXPECT_EQ(&first, &easynav::get_tf_info());
  easynav::TFInfo info;
  info.robot_frame = "base";
  easynav::set_tf_info(info);
  EXPECT_EQ(first.robot_frame, "base");
  easynav::set_tf_info(easynav::TFInfo());
}
