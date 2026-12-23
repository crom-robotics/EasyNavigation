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

#include <array>
#include <atomic>
#include <bitset>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/easynav_interfaces/msg/heartbeat.hpp"
#include "crom/easynav_interfaces/msg/safety_status.hpp"
#include "crom/std_msgs/msg/string.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_system/safety/ConfigurationFingerprint.hpp"
#include "easynav_system/safety/SafetyDevices.hpp"

namespace easynav::safety
{

/// @brief Where the heartbeat is published (easynav_interfaces/Heartbeat), every
/// "safety.heartbeat.period" seconds while EasyNav is active.
inline constexpr char kHeartbeatTopic[] = "easynav_heartbeat";

/// @brief Where the safety channel says its state (easynav_interfaces/SafetyStatus), if
/// "safety.status.timeout" is given.
inline constexpr char kSafetyStatusTopic[] = "easynav_safety_status";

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
 * - "safety.heartbeat.period" (s, default 0: off; required in safety mode): a Heartbeat is
 *   published on "easynav_heartbeat" from the real-time loop, so it stops if that loop does;
 *   each one is good for two periods.
 * - "safety.rt_monitor.*": the real-time loop is watched by CROM, not here. A cycle that ends
 *   more than "max_period_factor" periods (default 2.0) after it had to start is late: CROM
 *   counts it and says it. (Cycles slower than the period start later and later, until CROM
 *   skips one: their lateness adds up.) In safety mode, "max_late_cycles" (default 10) late
 *   ones among the last "window" cycles (default 0: as many, so in a row; at most 64) stop
 *   EasyNav. What CROM counts (late, skipped) is told in "diagnostics.rt_cycle": a WARN from a
 *   late cycle until one is on time, an ERROR if they stopped EasyNav; the heartbeat carries it
 *   too: RT_LATE, or RT_ERROR when there are as many as would stop EasyNav, in any mode (in
 *   safety mode, one last heartbeat when they do). CROM reacts only on the clock of the
 *   system: with the clock of a simulator a late cycle is told, and stops nothing. Memory
 *   allocated in a real-time step is counted and said by CROM in any mode, and stops nothing
 *   either unless it makes the cycles late.
 * - "safety.max_pose_age" (s, default 1.0; 0: off): a "robot_pose" older than this (its stamp,
 *   time of the domain), or not finite, is an ERROR ("diagnostics.robot_pose"); in safety mode,
 *   motion is also inhibited ("inhibit_motion": the robot brakes to zero) until it is usable.
 * - "safety.status.timeout" (s, default 0: off; required in safety mode): the safety channel's
 *   state (SafetyStatus) is received on "easynav_safety_status" and applied in every real-time
 *   cycle through NavState ("safety_status"): during a protective stop EasyNav commands zero
 *   and keeps the mission; a safely limited speed cuts the robot limits down. With no valid
 *   status within the timeout, it is a protective stop. Changes are told in
 *   "diagnostics.safety_status": a WARN in a protective stop, an ERROR if the status is lost.
 *
 * In safety mode the configuration is frozen from the first configure on: no parameter of any
 * node changes, whoever asks.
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

  /// @brief On activation: what was reported starts over.
  void on_activate();

  /// @brief First in every real-time cycle, at \p now: writes what the safety channel imposes,
  /// and checks the age of the robot pose.
  /// @return Whether what it says of any of them changed (see statuses()).
  bool cycle_rt(NavState & nav_state, crom::Time now);

  /// @brief Whether the safety channel is listened to ("safety.status.timeout" > 0).
  [[nodiscard]] bool is_safety_status_enabled() const {return safety_status_in_.has_value();}

  /// @brief What it last said of the safety channel ("diagnostics.safety_status"); null:
  /// nothing yet.
  [[nodiscard]] const crom::diagnostic_msgs::msg::DiagnosticStatus * channel_status() const
  {
    return channel_status_.message.empty() ? nullptr : &channel_status_;
  }

  /// @brief What it last said of the robot pose ("diagnostics.robot_pose"); null: nothing yet.
  [[nodiscard]] const crom::diagnostic_msgs::msg::DiagnosticStatus * pose_status() const
  {
    return last_pose_stale_ ? &pose_status_ : nullptr;
  }

  /// @brief In every real-time cycle, with what CROM counts of its loop so far: tells late
  /// cycles, and that they are over. @return Whether rt_status() changed.
  bool watch_rt_loop(NavState & nav_state, std::uint64_t late, std::uint64_t skipped);

  /// @brief The period of the heartbeat. None: no heartbeat.
  [[nodiscard]] std::optional<std::chrono::nanoseconds> heartbeat_period() const;

  /// @brief The rate of its stage. Without a heartbeat, one a loop can always give: beat()
  /// does nothing then.
  [[nodiscard]] double heartbeat_rate() const;

  /// @brief One heartbeat, at \p now, from the real-time loop. Nothing without a period.
  void beat(crom::Time now);

  /// @brief How long a real-time cycle of \p period may take before it is late.
  [[nodiscard]] std::chrono::nanoseconds rt_deadline(std::chrono::nanoseconds period) const;

  /// @brief In safety mode, this many late cycles...
  [[nodiscard]] std::uint32_t max_late_cycles() const {return max_late_cycles_;}

  /// @brief ...among this many of the last ones stop EasyNav.
  [[nodiscard]] std::uint32_t late_cycles_window() const {return late_cycles_window_;}

  /// @brief The real-time loop ended as \p rt says, with no cycle running any more: what
  /// CROM counted of it (late, skipped) is told in "diagnostics.rt_cycle". If its late cycles
  /// stopped it (safety mode), it is an ERROR. @return Why EasyNav must stop, or empty.
  std::string on_rt_loop_ended(NavState & nav_state, const crom::RunReport & rt);

  /// @brief What it last said of the real-time loop ("diagnostics.rt_cycle"); null: nothing.
  [[nodiscard]] const crom::diagnostic_msgs::msg::DiagnosticStatus * rt_status() const
  {
    return rt_reported_ ? &rt_status_ : nullptr;
  }

  /// @brief Everything it says in "diagnostics", as of now; null: nothing yet.
  [[nodiscard]] std::array<const crom::diagnostic_msgs::msg::DiagnosticStatus *, 3>
  statuses() const {return {channel_status(), pose_status(), rt_status()};}

  /// @brief "safety.mode", as of the last configure.
  [[nodiscard]] bool is_safety_mode() const {return safety_mode_;}

  /// @brief The CROM system file of the robot ("safety.system_file"; required in safety mode)
  /// and the name EasyNav has there ("safety.system_process").
  [[nodiscard]] const std::string & system_file() const {return system_file_;}
  [[nodiscard]] const std::string & system_process() const {return system_process_;}

  /// @brief "safety.lock_memory", as of the last configure.
  [[nodiscard]] bool is_memory_lock_requested() const {return lock_memory_;}

  /// @brief SHA-256 (hex) of every EasyNav parameter, as of the last configure.
  [[nodiscard]] std::string get_configuration_hash() const;

private:
  std::atomic<bool> safety_mode_ {false};
  std::string system_file_;
  std::string system_process_;
  std::atomic<bool> lock_memory_ {false};
  double max_linear_vel_ {0.0};
  double max_angular_vel_ {0.0};

  using Status = crom::diagnostic_msgs::msg::DiagnosticStatus;

  /// @brief Writes what the safety channel imposes at \p now; reports its changes.
  /// @return Whether what it reports changed.
  bool check_channel(NavState & nav_state, crom::Time now);

  /// @brief Takes what the safety channel said last, if it is new.
  void listen_to_channel(crom::Time now);

  /// @brief Reports \p message about the safety channel.
  void report_channel(NavState & nav_state, std::uint8_t level, const char * message);

  /// @brief Checks the age of "robot_pose" at \p now; reports and, in safety mode, inhibits.
  /// @return Whether what it reports changed.
  bool check_pose_age(NavState & nav_state, crom::Time now);

  // Safety channel: received and applied in the real-time loop. Not a declared input of its
  // stage: CROM holds a stage whose input expired, and this one has to run to stop the robot.
  double safety_status_timeout_ {0.0};
  std::optional<crom::In<crom::easynav_interfaces::msg::SafetyStatus>> safety_status_in_;
  SafetyDevices channel_;
  // What was last told of it, and whether it is to be told again (EasyNav was activated).
  std::optional<SafetyDevices::Evaluation> last_channel_;
  bool tell_channel_again_ {false};
  Status channel_status_;

  // Heartbeat: published from the real-time loop only, once active.
  double heartbeat_period_ {0.0};
  crom::easynav_interfaces::msg::Heartbeat heartbeat_;
  std::optional<crom::Out<crom::easynav_interfaces::msg::Heartbeat>> heartbeat_out_;

  // Age of the robot pose, checked from the real-time loop.
  double max_pose_age_ {1.0};
  crom::Duration max_pose_age_limit_ {std::chrono::seconds(1)};
  std::optional<bool> last_pose_stale_;
  Status pose_status_;

  // Late real-time cycles: CROM counts them and reacts; told here when the loop ends.
  double max_period_factor_ {2.0};
  std::uint32_t max_late_cycles_ {10};
  std::uint32_t late_cycles_window_ {10};
  bool rt_reported_ {false};
  // What CROM last counted, and whether any came since the last heartbeat.
  std::uint64_t late_cycles_ {0};
  bool late_since_beat_ {false};
  // The last cycles, the newest in bit 0: 1, late. Too many of them, since the last heartbeat.
  std::bitset<64> late_history_;
  bool too_many_late_since_beat_ {false};
  Status rt_status_;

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
