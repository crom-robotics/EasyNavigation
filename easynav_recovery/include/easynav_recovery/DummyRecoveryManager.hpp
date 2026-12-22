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
/// \brief Declaration of the DummyRecoveryManager class.

#ifndef EASYNAV_RECOVERY__DUMMYRECOVERYMANAGER_HPP_
#define EASYNAV_RECOVERY__DUMMYRECOVERYMANAGER_HPP_

#include <atomic>
#include <cstdint>
#include <string>

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"

namespace easynav
{

/**
 * @class DummyRecoveryManager
 * @brief A "dummy" recovery system: it never diagnoses, commands or asks anything.
 *
 * Loaded by RecoveryManagerNode when "recovery_manager.plugin" is not set, so EasyNav runs with
 * no recovery unless one is configured. It serves as an example of the minimum a
 * RecoveryManagerBase implementation needs, and counts its calls so tests can check what the
 * host forwards to it.
 *
 * It can be told to ask for one thing, to show how and for the tests of the system:
 * "recovery_manager.reconfigure_after" (0: never) is the number of updates after which, if
 * no parameter is changed yet, it asks EasyNav to set the number
 * "recovery_manager.reconfigure_value" on "recovery_manager.reconfigure_parameter" of the
 * node "recovery_manager.reconfigure_node"; "recovery_manager.restore_after" (0: never),
 * the number of updates after which it asks for what was changed to be restored. Each is
 * asked once: a reconfiguration makes the recovery manager again.
 */
class DummyRecoveryManager : public easynav::RecoveryManagerBase
{
public:
  DummyRecoveryManager() = default;
  ~DummyRecoveryManager() = default;

  void on_initialize() override;

  /// @brief Called when EasyNav is activated.
  void on_activate() override {active_ = true;}

  /// @brief Called when EasyNav is deactivated.
  void on_deactivate() override {active_ = false;}

  /// @brief Whether EasyNav is active, as forwarded by the host.
  [[nodiscard]] bool is_active() const {return active_;}

  /// @brief Number of non-RT cycles run.
  [[nodiscard]] uint64_t get_update_count() const {return update_count_;}

  /// @brief Number of RT cycles run.
  [[nodiscard]] uint64_t get_update_rt_count() const {return update_rt_count_;}

protected:
  /// @brief Does nothing.
  void update(NavState & nav_state) override;

  /// @brief Does nothing: never commands the robot.
  bool update_rt(NavState & nav_state) override;

private:
  std::atomic<bool> active_ {false};
  std::atomic<uint64_t> update_count_ {0};
  std::atomic<uint64_t> update_rt_count_ {0};

  std::int64_t reconfigure_after_ {0};
  std::int64_t restore_after_ {0};
  std::string reconfigure_node_;
  std::string reconfigure_parameter_;
  double reconfigure_value_ {0.0};
  bool asked_ {false};
};

}  // namespace easynav

#endif  // EASYNAV_RECOVERY__DUMMYRECOVERYMANAGER_HPP_
