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
/// \brief Implementation of the VelocityMux class.

#include <cstddef>
#include <utility>

#include "easynav_controller/VelocityMux.hpp"

namespace easynav
{

void
VelocityMux::propose(VelocitySource source, const geometry_msgs::msg::TwistStamped & cmd)
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_[static_cast<std::size_t>(source)] = cmd;
}

VelocityMux::Selection
VelocityMux::select(bool paused)
{
  // Take every proposal, so none of them lingers into the next cycle.
  std::optional<geometry_msgs::msg::TwistStamped> override_cmd, takeover, controller;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    override_cmd = std::exchange(
      pending_[static_cast<std::size_t>(VelocitySource::OVERRIDE)], std::nullopt);
    takeover = std::exchange(
      pending_[static_cast<std::size_t>(VelocitySource::TAKEOVER)], std::nullopt);
    controller = std::exchange(
      pending_[static_cast<std::size_t>(VelocitySource::CONTROLLER)], std::nullopt);
  }

  Selection selection;
  if (override_cmd) {
    selection = {*override_cmd, Choice::OVERRIDE, true, false};
  } else if (takeover) {
    selection = {*takeover, Choice::TAKEOVER, true, true};
  } else if (paused) {
    geometry_msgs::msg::TwistStamped stop;
    stop.header = controller ? controller->header : last_target_.header;
    selection = {stop, Choice::PAUSED, controller.has_value(), true};
  } else if (controller) {
    selection = {*controller, Choice::CONTROLLER, true, true};
  } else {
    selection = {last_target_, Choice::NONE, false, true};
  }

  last_target_ = selection.cmd;
  last_choice_ = selection.choice;
  return selection;
}

void
VelocityMux::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = {};
  last_target_ = geometry_msgs::msg::TwistStamped();
  last_choice_ = Choice::NONE;
}

}  // namespace easynav
