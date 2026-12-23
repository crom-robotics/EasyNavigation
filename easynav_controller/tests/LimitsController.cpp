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
/// \brief A controller for the tests: it says which robot limits it was given.

#include <string>

#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/RobotLimits.hpp"

namespace easynav_controller_tests
{

/// It asks for the robot limits as controllers do: while it initializes, with deprecated
/// names of its own ("old_max_speed", "old_max_turn", "old_max_acc"), and in every update.
/// Both answers are left in the navigation state.
class LimitsController : public easynav::ControllerMethodBase
{
public:
  void on_initialize() override
  {
    at_initialize_ = get_robot_limits(
      easynav::LegacyRobotLimitNames{
        "old_max_speed", "", "old_max_turn", "old_max_acc", "", "", ""});
  }

protected:
  void update_rt(easynav::NavState & nav_state) override
  {
    static const std::string at_initialize = "test.limits_at_initialize";
    static const std::string in_update = "test.limits";
    nav_state.set(at_initialize, at_initialize_);
    nav_state.set(in_update, get_robot_limits());
  }

private:
  easynav::RobotLimits at_initialize_;
};

}  // namespace easynav_controller_tests

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav_controller_tests::LimitsController, easynav::ControllerMethodBase)
