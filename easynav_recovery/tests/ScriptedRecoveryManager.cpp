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
/// \brief A recovery manager for the tests: it does what its parameters say, and all it does
/// is seen in the navigation state or in what it asks of the system.

#include <cstdint>
#include <stdexcept>
#include <string>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"

namespace easynav_recovery_tests
{

/// Real-time update: proposes what ".rt" says ("nothing", "takeover", "override", "both"),
/// with ".vx" as linear x, what it read of "recovery_tests.input" as linear y and the number
/// of the update as angular z. Every ".fail_rt_every" of them throws (0: never), before
/// proposing or, with ".fail_rt_late", after. With ".only_active", nothing while EasyNav is
/// not active.
///
/// Other update: counts in "recovery_tests.updates", from what the navigation state had; says
/// in "recovery_tests.active" whether EasyNav is active; asks the system what ".ask" says
/// ("abort", "hold", "release", "shutdown"); throws with ".fail".
class ScriptedRecoveryManager : public easynav::RecoveryManagerBase
{
public:
  void on_initialize() override
  {
    rt_ = parameter("rt", "nothing");
    vx_ = parameter("vx", 0.5);
    fail_rt_every_ = parameter("fail_rt_every", 0);
    fail_rt_late_ = parameter("fail_rt_late", false);
    only_active_ = parameter("only_active", false);
    ask_ = parameter("ask", "");
    fail_ = parameter("fail", false);
  }

  void on_activate() override {active_ = true;}
  void on_deactivate() override {active_ = false;}

protected:
  void update(easynav::NavState & nav_state) override
  {
    static const std::string updates_key = "recovery_tests.updates";
    static const std::string active_key = "recovery_tests.active";
    if (fail_) {throw std::runtime_error("update fails");}
    const std::int64_t before =
      nav_state.has(updates_key) ? nav_state.get<std::int64_t>(updates_key) : 0;
    nav_state.set(updates_key, before + 1);
    nav_state.set(active_key, active_);

    if (ask_ == "abort") {
      abort_mission("scripted abort");
    } else if (ask_ == "hold") {
      hold_mission_progress(true);
    } else if (ask_ == "release") {
      hold_mission_progress(false);
    } else if (ask_ == "shutdown") {
      request_shutdown("scripted shutdown");
    }
  }

  bool update_rt(easynav::NavState & nav_state) override
  {
    static const std::string input_key = "recovery_tests.input";
    if (only_active_ && !active_) {return false;}
    ++updates_rt_;
    const bool fails = fail_rt_every_ > 0 && updates_rt_ % fail_rt_every_ == 0;
    if (fails && !fail_rt_late_) {throw std::runtime_error("update_rt fails");}

    cmd_.header.stamp = easynav::to_stamp(cycle().now());
    cmd_.header.frame_id = easynav::get_tf_info().robot_frame;
    cmd_.twist.linear.x = vx_;
    cmd_.twist.linear.y = nav_state.has(input_key) ? nav_state.get<double>(input_key) : 0.0;
    cmd_.twist.angular.z = static_cast<double>(updates_rt_);
    const bool takeover = rt_ == "takeover" || rt_ == "both";
    const bool override_all = rt_ == "override" || rt_ == "both";
    if (takeover) {command_velocity(nav_state, cmd_);}
    if (override_all) {override_velocity(nav_state, cmd_);}

    if (fails) {throw std::runtime_error("update_rt fails late");}
    return takeover || override_all;
  }

private:
  // The tests run the two updates one after the other: no lock.
  std::string rt_;
  std::string ask_;
  double vx_ {0.5};
  std::int64_t fail_rt_every_ {0};
  bool fail_rt_late_ {false};
  bool only_active_ {false};
  bool fail_ {false};
  bool active_ {false};
  std::int64_t updates_rt_ {0};
  crom::geometry_msgs::msg::TwistStamped cmd_;
};

}  // namespace easynav_recovery_tests

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  easynav_recovery_tests::ScriptedRecoveryManager, easynav::RecoveryManagerBase)
