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
/// \brief What controllers ask in every real-time cycle allocates nothing.

#include <set>
#include <string>

#include "gtest/gtest.h"

#include "easynav_common/testing/Allocations.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_common/testing/Initialize.hpp"

using easynav::testing::allocations_of;

namespace
{

class Controller : public easynav::ControllerMethodBase
{
public:
  void on_initialize() override {}
  void update_rt(easynav::NavState &) override {}
};

class Owner : public easynav::RobotLimitsProvider
{
public:
  easynav::RobotLimits get_robot_limits() const override {return limits;}
  bool is_robot_limit_configured(const std::string & field) const override
  {
    return configured.count(field) > 0;
  }
  void set_robot_limits(const easynav::RobotLimits & value) override {limits = value;}

  easynav::RobotLimits limits;
  std::set<std::string> configured;
};

}  // namespace

class RobotLimitsAllocationTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::testing::initialize(controller_, node_, "plugin");}

  easynav::testing::Domain domain_;
  crom::Component node_ {
    "controller_node", "/", easynav::testing::Parameters().set("plugin.v", 0.3).arguments()};
  Controller controller_;
  Owner owner_;
};

TEST_F(RobotLimitsAllocationTest, WithoutAnOwnerAskingForTheLimitsAllocatesNothing)
{
  EXPECT_EQ(allocations_of([&] {(void)controller_.get_robot_limits();}), 0u);
}

TEST_F(RobotLimitsAllocationTest, WithAnOwnerItAllocatesNothingWhateverIsConfigured)
{
  controller_.set_robot_limits_provider(&owner_);
  owner_.limits.max_linear_decel = 3.0;
  (void)controller_.get_robot_limits();  // Its names are made once.
  EXPECT_EQ(allocations_of([&] {(void)controller_.get_robot_limits();}), 0u);
  EXPECT_DOUBLE_EQ(controller_.get_robot_limits().max_lateral_decel, 3.0) << "follows the linear";
  owner_.configured = {"max_lateral_decel", "max_lateral_vel"};
  owner_.limits.max_lateral_decel = 0.7;
  EXPECT_EQ(allocations_of([&] {(void)controller_.get_robot_limits();}), 0u);
  EXPECT_DOUBLE_EQ(controller_.get_robot_limits().max_lateral_decel, 0.7) << "its own";
}

TEST_F(RobotLimitsAllocationTest, ADeprecatedNameStillGivesItsLimit)
{
  controller_.set_robot_limits_provider(&owner_);
  easynav::LegacyRobotLimitNames legacy;
  legacy.max_linear_decel = "v";
  EXPECT_DOUBLE_EQ(controller_.get_robot_limits(legacy).max_linear_decel, 0.3);
}
