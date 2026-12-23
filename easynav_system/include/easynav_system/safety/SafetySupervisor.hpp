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
/// \brief Declaration of the SafetySupervisor class.

#ifndef EASYNAV_SYSTEM__SAFETY__SAFETYSUPERVISOR_HPP_
#define EASYNAV_SYSTEM__SAFETY__SAFETYSUPERVISOR_HPP_

#include <atomic>
#include <mutex>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_system/safety/ConfigurationFingerprint.hpp"

namespace easynav::safety
{

/**
 * @class SafetySupervisor
 * @brief What SystemNode does for safety, kept out of the navigation logic.
 *
 * Its parameters, in SystemNode:
 * - "safety.plc_limits.*": the limits configured in the safety channel (e.g. the PLC's safely
 *   limited speed). Not applied to the commands (controller_node's "robot_limits" are, in any
 *   mode): "robot_limits" may not exceed them.
 * - "safety.mode" (default false) makes EasyNav stricter: "safety.plc_limits.*", the command
 *   keepalive and timeout, and real-time scheduling (checked on configure, and required of
 *   the real-time loop) are required, and reconfiguration requests are rejected.
 * - "safety.lock_memory" (default false, any mode): the process memory is locked before
 *   EasyNav is activated, with or without real time (in real time CROM locks it anyway); if
 *   RLIMIT_MEMLOCK does not allow it, configuring fails.
 * - "safety.heartbeat.period" (s, default 0: off; required in safety mode), "safety.status.timeout"
 *   (s, default 0: off; required in safety mode) and "safety.max_pose_age" (s, default 1.0;
 *   0: off) are checked here; what they turn on is not in the supervisor yet (see below).
 *
 * Every configure, it fingerprints the configuration: a SHA-256 of every parameter, logged and
 * shared in NavState ("configuration_hash"), with the parameters saved in the log directory
 * ("easynav_configuration_[<ns>_]<hash>.txt") and published, latched, on "easynav_configuration".
 */
class SafetySupervisor
{
public:
  /// @brief Declares \p node's (SystemNode) safety parameters, reads and checks them, before
  /// the other nodes configure.
  bool check_system(crom::Component & node);

  /// @brief Checks \p controller against "safety.plc_limits" and what "safety.mode" requires.
  bool check_controller(ControllerNode & controller) const;

  /// @brief After a successful configure: fingerprints \p nodes.
  void on_configured(const Nodes & nodes, NavState & nav_state);

  /// @brief Whether a reconfiguration may be requested; logs why not.
  bool allows_reconfiguration(const std::string & reason) const;

  // Step 4 (heartbeat, pose age, the reaction to late real-time cycles) and step 5 (safety
  // channel) add here what runs first in every real-time cycle: on_activate(), cycle_rt().

  /// @brief "safety.mode", as of the last configure.
  [[nodiscard]] bool is_safety_mode() const {return safety_mode_;}

  /// @brief "safety.lock_memory", as of the last configure.
  [[nodiscard]] bool is_memory_lock_requested() const {return lock_memory_;}

  /// @brief SHA-256 (hex) of every EasyNav parameter, as of the last configure.
  [[nodiscard]] std::string get_configuration_hash() const;

private:
  std::atomic<bool> safety_mode_ {false};
  std::atomic<bool> lock_memory_ {false};
  double max_linear_vel_ {0.0};
  double max_angular_vel_ {0.0};
  // Checked only, until their steps: heartbeat and pose age (4), safety channel (5).
  double heartbeat_period_ {0.0};
  double safety_status_timeout_ {0.0};
  double max_pose_age_ {1.0};

  /// @brief SystemNode, which logs for the supervisor (set by check_system()).
  crom::Component * node_ {nullptr};
  std::string namespace_;
  /// @brief Latched: whoever comes later still reads the last configuration.
  std::optional<crom::Out<crom::std_msgs::msg::String>> configuration_out_;

  std::string configuration_hash_;
  mutable std::mutex configuration_hash_mutex_;
};

}  // namespace easynav::safety

#endif  // EASYNAV_SYSTEM__SAFETY__SAFETYSUPERVISOR_HPP_
