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
/// \brief Implementation of the DummyRecoveryManager class.

#include "easynav_recovery/DummyRecoveryManager.hpp"

namespace easynav
{

void
DummyRecoveryManager::on_initialize()
{
  reconfigure_after_ = parameter("reconfigure_after", 0);
  restore_after_ = parameter("restore_after", 0);
  reconfigure_node_ = parameter("reconfigure_node", "");
  reconfigure_parameter_ = parameter("reconfigure_parameter", "");
  reconfigure_value_ = parameter("reconfigure_value", 0.0);
  asked_ = false;
}

void
DummyRecoveryManager::update(
  [[maybe_unused]] crom::Cycle & cycle)
{
  const auto updates = static_cast<std::int64_t>(++update_count_);
  if (asked_) {
    return;
  }
  const bool changed = !get_reconfigured_parameters().empty();
  if (!changed && reconfigure_after_ > 0 && updates >= reconfigure_after_) {
    asked_ = true;
    request_reconfigure(
      {{reconfigure_node_, {reconfigure_parameter_, reconfigure_value_}}},
      "the dummy recovery manager was told to");
  } else if (changed && restore_after_ > 0 && updates >= restore_after_) {
    asked_ = true;
    request_restore_parameters("the dummy recovery manager was told to");
  }
}

bool
DummyRecoveryManager::update_rt(
  [[maybe_unused]] crom::Cycle & cycle)
{
  update_rt_count_++;
  return false;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::DummyRecoveryManager, easynav::RecoveryManagerBase)
