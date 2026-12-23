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
/// \brief Implementation of the SafetySupervisor class.

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "crom/diagnostic_msgs/msg/key_value.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_system/RealTime.hpp"
#include "easynav_system/safety/SafetySupervisor.hpp"

namespace easynav::safety
{

namespace
{

using crom::easynav_interfaces::msg::Heartbeat;
using crom::easynav_interfaces::msg::SafetyStatus;

// Built once: used in every real-time cycle.
const std::string kRobotPose {"robot_pose"};  // NOLINT(runtime/string)
const std::string kInhibitMotion {kInhibitMotionKey};  // NOLINT(runtime/string)
const std::string kDiagnosticsGroup {"diagnostics"};  // NOLINT(runtime/string)
const std::string kSafetyStatus {kSafetyStatusKey};  // NOLINT(runtime/string)
const std::string kChannelDiagnostic {"diagnostics.safety_status"};  // NOLINT(runtime/string)
const std::string kPoseDiagnostic {"diagnostics.robot_pose"};  // NOLINT(runtime/string)
const std::string kRtDiagnostic {"diagnostics.rt_cycle"};  // NOLINT(runtime/string)

// The longest a period may be: what CROM takes as the period of a stage.
constexpr double kLongestPeriod = 86400.0;
// The most cycles CROM looks back at for late ones (crom::Schedule::on_miss()).
constexpr std::int64_t kWidestWindow = 64;
// The heartbeats kept besides the last one, for a reader that drains them.
constexpr std::uint32_t kHeartbeatsKept = 16;
// The longest message about the robot pose: reserved once, written in real time.
constexpr std::size_t kPoseMessageSize = 160;
constexpr std::size_t kRtMessageSize = 200;
constexpr std::size_t kChannelMessageSize = 200;
constexpr std::size_t kDeviceNameSize = 64;
// The stage of a heartbeat that is off (Hz): slower than any loop.
constexpr double kIdleRate = 0.001;

std::chrono::nanoseconds nanoseconds(double seconds)
{
  return std::chrono::nanoseconds(std::llround(seconds * 1e9));
}

// The value of a parameter of \p node, declared if it was not. One CROM refuses (not a
// number) is reported like any other invalid value.
template<typename T>
T read(
  crom::Component & node, const std::string & name, const T & default_value,
  std::vector<std::string> & errors)
{
  try {
    return node.param(name, default_value).get();
  } catch (const crom::Error & e) {
    errors.push_back(name + " (" + e.what() + ")");
    return default_value;
  }
}

}  // namespace

bool
SafetySupervisor::check_system(crom::Component & node)
{
  node_ = &node;
  namespace_ = node.node_namespace();
  if (!configuration_out_) {
    crom::Options latched;
    latched.depth = 1;
    latched.reliable = true;
    latched.transient_local = true;
    configuration_out_.emplace(
      node.connect_out<crom::std_msgs::msg::String>("easynav_configuration", latched));
  }

  std::vector<std::string> errors;
  safety_mode_ = read(node, "safety.mode", false, errors);
  lock_memory_ = read(node, "safety.lock_memory", false, errors);
  // Limits configured in the safety channel, checked against robot_limits (0: not given).
  max_linear_vel_ = read(node, "safety.plc_limits.max_linear_vel", 0.0, errors);
  max_angular_vel_ = read(node, "safety.plc_limits.max_angular_vel", 0.0, errors);
  heartbeat_period_ = read(node, "safety.heartbeat.period", 0.0, errors);
  safety_status_timeout_ = read(node, "safety.status.timeout", 0.0, errors);
  max_pose_age_ = read(node, "safety.max_pose_age", 1.0, errors);
  max_period_factor_ = read(node, "safety.rt_monitor.max_period_factor", 2.0, errors);
  const std::int64_t max_late_cycles =
    read(node, "safety.rt_monitor.max_late_cycles", std::int64_t{10}, errors);
  const std::int64_t window = read(node, "safety.rt_monitor.window", std::int64_t{0}, errors);
  // Read in any mode: it is part of the configuration that is fingerprinted.
  const bool use_real_time = read(node, "use_real_time", true, errors);

  for (const auto & [name, value] : {
      std::pair<std::string, double>{"safety.plc_limits.max_linear_vel", max_linear_vel_},
      std::pair<std::string, double>{"safety.plc_limits.max_angular_vel", max_angular_vel_}})
  {
    if (!std::isfinite(value) || value < 0.0 || (safety_mode_ && value == 0.0)) {
      errors.push_back(
        name + " = " + std::to_string(value) +
        (safety_mode_ ? " (> 0, required in safety.mode)" : " (>= 0)"));
    }
  }
  if (!std::isfinite(heartbeat_period_) || heartbeat_period_ < 0.0 ||
    (safety_mode_ && heartbeat_period_ == 0.0))
  {
    errors.push_back(
      "safety.heartbeat.period = " + std::to_string(heartbeat_period_) +
      (safety_mode_ ? " (> 0, required in safety.mode)" : " (>= 0)"));
  }
  if (!std::isfinite(safety_status_timeout_) || safety_status_timeout_ < 0.0 ||
    (safety_mode_ && safety_status_timeout_ == 0.0))
  {
    errors.push_back(
      "safety.status.timeout = " + std::to_string(safety_status_timeout_) +
      (safety_mode_ ? " (> 0, required in safety.mode)" : " (>= 0)"));
  }
  if (!std::isfinite(max_pose_age_) || max_pose_age_ < 0.0) {
    errors.push_back("safety.max_pose_age = " + std::to_string(max_pose_age_) + " (>= 0)");
  } else {
    // Once, here: nothing is converted in the real-time cycle.
    max_pose_age_limit_ = crom::Duration::from_seconds(max_pose_age_);
  }
  if (std::isfinite(heartbeat_period_) && heartbeat_period_ > kLongestPeriod) {
    errors.push_back(
      "safety.heartbeat.period = " + std::to_string(heartbeat_period_) + " (at most a day)");
  }
  if (!std::isfinite(max_period_factor_) || max_period_factor_ <= 1.0 ||
    max_period_factor_ > 1000.0)
  {
    errors.push_back(
      "safety.rt_monitor.max_period_factor = " + std::to_string(max_period_factor_) +
      " (> 1, at most 1000)");
    max_period_factor_ = 2.0;
  }
  system_file_ = read(node, "safety.system_file", std::string(), errors);
  system_process_ = read(node, "safety.system_process", std::string("easynav"), errors);
  if (safety_mode_ && system_file_.empty()) {
    errors.push_back(
      "safety.system_file = \"\" (the system of the robot, required in safety.mode)");
  }
  // What CROM looks back at: at most kWidestWindow cycles.
  const bool late_cycles_valid = max_late_cycles >= 1 && max_late_cycles <= kWidestWindow;
  if (!late_cycles_valid) {
    errors.push_back(
      "safety.rt_monitor.max_late_cycles = " + std::to_string(max_late_cycles) +
      " (from 1 to " + std::to_string(kWidestWindow) + ")");
  }
  const bool window_valid = window == 0 ||
    (window >= std::max<std::int64_t>(max_late_cycles, 1) && window <= kWidestWindow);
  if (!window_valid) {
    errors.push_back(
      "safety.rt_monitor.window = " + std::to_string(window) +
      " (0: as many as max_late_cycles; or from max_late_cycles to " +
      std::to_string(kWidestWindow) + ")");
  }
  // Always something CROM takes, also when configuring fails.
  max_late_cycles_ = late_cycles_valid ? static_cast<std::uint32_t>(max_late_cycles) : 10u;
  late_cycles_window_ = window_valid && window != 0 && late_cycles_valid ?
    static_cast<std::uint32_t>(window) : max_late_cycles_;

  // Each heartbeat is good for two periods: who reads it sees when EasyNav stops. The last
  // ones are kept, so that a reader that drains them finds no gap in their sequence. Its
  // memory is reserved whole, as real time needs. Made again on every configure.
  heartbeat_out_.reset();
  if (std::isfinite(heartbeat_period_) && heartbeat_period_ > 0.0 &&
    heartbeat_period_ <= kLongestPeriod)
  {
    crom::Options options;
    options.depth = 1;
    options.reliable = true;
    options.capacity = 512;
    options.history = kHeartbeatsKept;
    options.valid_for = nanoseconds(2.0 * heartbeat_period_);
    heartbeat_out_.emplace(
      node.connect_out<Heartbeat>(kHeartbeatTopic, options.as_fixed()));
  }
  heartbeat_.safety_mode = safety_mode_;

  // Made again on every configure: what was received before is forgotten.
  safety_status_in_.reset();
  if (std::isfinite(safety_status_timeout_) && safety_status_timeout_ > 0.0) {
    channel_.configure(safety_status_timeout_);
    crom::Options options;
    options.depth = 1;
    options.reliable = true;
    try {
      safety_status_in_.emplace(node.connect_in<SafetyStatus>(kSafetyStatusTopic, options));
    } catch (const crom::Error & e) {
      errors.push_back(
        std::string("safety.status.timeout: unable to listen to ") + kSafetyStatusTopic + ": " +
        e.what());
    }
  }

  channel_status_.name = "safety_status";
  channel_status_.hardware_id = node.name();
  channel_status_.message.reserve(kChannelMessageSize);
  channel_status_.values.clear();
  channel_status_.values.reserve(2);
  pose_status_.name = "robot_pose";
  pose_status_.hardware_id = node.name();
  pose_status_.message.reserve(kPoseMessageSize);
  rt_status_.message.reserve(kRtMessageSize);
  rt_status_.name = "rt_cycle";
  rt_status_.hardware_id = node.name();

  // Checked now, before anything is activated, whoever drives SystemNode.
  if (safety_mode_) {
    if (!use_real_time) {
      errors.push_back("use_real_time = false (required in safety.mode)");
    } else if (const auto error = check_real_time_priority(kRealTimePriority); !error.empty()) {
      errors.push_back("safety.mode requires real-time scheduling: " + error);
    } else if (const auto error = check_memory_lock(); !error.empty()) {
      // CROM keeps the memory in RAM in real time: without it, it gives none.
      errors.push_back("safety.mode requires real-time scheduling: " + error);
    }
  }
  if (lock_memory_) {
    if (const auto error = check_memory_lock(); !error.empty()) {
      errors.push_back("safety.lock_memory: " + error);
    }
  }

  for (const auto & error : errors) {
    node.error("Invalid parameter: %s", error.c_str());
  }
  return errors.empty();
}

bool
SafetySupervisor::check_controller(ControllerNode & controller) const
{
  std::vector<std::string> errors;

  if (safety_mode_) {
    for (const auto & [name, default_value] : {
        std::pair<std::string, double>{"cmd_timeout", 0.5},
        std::pair<std::string, double>{"cmd_vel_keepalive_period", 0.0}})
    {
      if (!(read(controller, name, default_value, errors) > 0.0)) {
        errors.push_back("controller_node." + name + " must be > 0 in safety.mode");
      }
    }
  }

  // The limits enforced, deprecated per-controller ones included.
  const auto limits = controller.get_robot_limits();
  auto check = [&](const std::string & name, double value, double limit, const char * safety) {
      if (limit > 0.0 && std::abs(value) > limit) {
        errors.push_back(
          "controller_node.robot_limits." + name + " = " + std::to_string(value) +
          " exceeds system_node." + safety + " = " + std::to_string(limit));
      }
    };
  check(
    "max_linear_vel", limits.max_linear_vel, max_linear_vel_,
    "safety.plc_limits.max_linear_vel");
  check(
    "min_linear_vel", limits.min_linear_vel, max_linear_vel_,
    "safety.plc_limits.max_linear_vel");
  check(
    "max_lateral_vel", limits.max_lateral_vel, max_linear_vel_,
    "safety.plc_limits.max_linear_vel");
  check(
    "max_vertical_vel", limits.max_vertical_vel, max_linear_vel_,
    "safety.plc_limits.max_linear_vel");
  check(
    "max_angular_vel", limits.max_angular_vel, max_angular_vel_,
    "safety.plc_limits.max_angular_vel");

  for (const auto & error : errors) {
    crom::Component & logger = node_ != nullptr ? *node_ : controller;
    logger.error("Invalid parameter: %s", error.c_str());
  }
  return errors.empty();
}

void
SafetySupervisor::on_configured(const Nodes & nodes, NavState & nav_state)
{
  const auto dump = configuration_dump(nodes);
  const auto hash = sha256_hex(dump);
  {
    std::lock_guard<std::mutex> lock(configuration_hash_mutex_);
    configuration_hash_ = hash;
  }
  nav_state.set("configuration_hash", hash);
  // Without a safety channel, no restriction; with it, a stop until its first status.
  nav_state.set(
    kSafetyStatus,
    safety_status_in_ ? channel_.evaluate(crom::Time()).state : SafetyChannelState());
  heartbeat_.configuration_hash = hash;

  // Saved and published, to see what differs when two fingerprints do.
  const auto path =
    (std::filesystem::path(log_directory()) / dump_file_name(namespace_, hash)).string();
  const auto error = save_dump(dump, path);
  if (configuration_out_) {
    crom::std_msgs::msg::String msg;
    msg.data = "# SHA-256: " + hash + "\n" + dump;
    configuration_out_->set(msg);
  }

  // What was checked and signed is what runs.
  if (safety_mode_) {
    for (const auto & [name, node] : nodes) {
      node->freeze_parameters("[safety.mode] the configuration is frozen");
    }
  }

  if (node_ == nullptr) {
    return;
  }
  node_->info(
    "%sConfiguration SHA-256: %s (%s). Plugins:%s", safety_mode_ ? "[safety.mode] " : "",
    hash.c_str(), path.c_str(), loaded_plugins(nodes).c_str());
  if (!error.empty()) {
    node_->warn("Unable to save the configuration in %s: %s", path.c_str(), error.c_str());
  }
}

bool
SafetySupervisor::allows_reconfiguration(const std::string & reason) const
{
  if (safety_mode_) {
    if (node_ != nullptr) {
      node_->error(
        "[safety.mode] Reconfiguration rejected (%s): the configuration is frozen",
        reason.c_str());
    }
    return false;
  }
  return true;
}

void
SafetySupervisor::on_activate()
{
  last_pose_stale_.reset();
  tell_channel_again_ = true;
  late_history_.reset();
  late_since_beat_ = false;
  too_many_late_since_beat_ = false;
}

bool
SafetySupervisor::cycle_rt(NavState & nav_state, crom::Time now)
{
  const bool channel_changed = check_channel(nav_state, now);
  const bool pose_changed = check_pose_age(nav_state, now);
  return channel_changed || pose_changed;
}

void
SafetySupervisor::listen_to_channel(crom::Time now)
{
  try {
    // The latest of each device: none hides what another says.
    safety_status_in_->drain(
      [&](const SafetyStatus & status, const crom::SampleInfo & sample) {
        channel_.received(status, sample.writer, sample.stamp, now);
      });
    if (safety_status_in_->get() == nullptr) {
      channel_.expired();  // Its publisher says how long it is good for ("valid_for").
    }
  } catch (const std::exception & e) {
    channel_.unreadable(e.what());
  }
}

bool
SafetySupervisor::check_channel(NavState & nav_state, crom::Time now)
{
  if (!safety_status_in_) {
    // Turned off: what was told of it does not hold any more.
    if (last_channel_) {
      last_channel_.reset();
      report_channel(nav_state, Status::OK, "Safety channel: not used");
      return true;
    }
    return false;
  }

  listen_to_channel(now);
  const auto evaluation = channel_.evaluate(now);
  nav_state.set(kSafetyStatus, evaluation.state);
  if (!tell_channel_again_ && last_channel_ && *last_channel_ == evaluation) {
    return false;  // Only changes.
  }
  tell_channel_again_ = false;
  last_channel_ = evaluation;

  // Written in a buffer and in memory reserved before: nothing is allocated here.
  char message[kChannelMessageSize];
  // Who says it, if it has a name: " of <name>".
  char who[kDeviceNameSize];
  const char * const name = channel_.name(evaluation.device);
  std::snprintf(who, sizeof(who), "%s%s", *name != '\0' ? " of " : "", name);
  std::uint8_t level = Status::ERROR;
  switch (evaluation.condition) {
    case SafetyDevices::Condition::NO_STATUS:
      std::snprintf(
        message, sizeof(message), "No safety status received on %s: robot stopped",
        kSafetyStatusTopic);
      break;
    case SafetyDevices::Condition::STALE:
      std::snprintf(
        message, sizeof(message), "No safety status%s for more than %g s: robot stopped", who,
        safety_status_timeout_);
      break;
    case SafetyDevices::Condition::INVALID:
      std::snprintf(
        message, sizeof(message), "Invalid safety status%s (%s): robot stopped", who,
        channel_.invalid_reason(evaluation.device));
      break;
    case SafetyDevices::Condition::VALID:
      level = evaluation.state.protective_stop ? Status::WARN : Status::OK;
      const char * const stop = evaluation.state.protective_stop ?
        "Protective stop by the safety channel" : "Safety channel: no stop";
      if (std::isfinite(evaluation.state.max_linear_vel)) {
        std::snprintf(
          message, sizeof(message), "%s%s, speed limited to %g m/s, %g rad/s", stop, who,
          evaluation.state.max_linear_vel, evaluation.state.max_angular_vel);
      } else {
        std::snprintf(
          message, sizeof(message), "%s%s", stop, evaluation.state.protective_stop ? who : "");
      }
      break;
  }

  if (const auto * last = channel_.last_status(evaluation.device)) {
    channel_status_.values.resize(2);
    channel_status_.values[0].key = "active_field";
    channel_status_.values[0].value = last->active_field;
    channel_status_.values[1].key = "muting";
    channel_status_.values[1].value = last->muting ? "true" : "false";
  } else {
    channel_status_.values.clear();
  }
  report_channel(nav_state, level, message);
  return true;
}

void
SafetySupervisor::report_channel(NavState & nav_state, std::uint8_t level, const char * message)
{
  channel_status_.level = level;
  channel_status_.message.assign(message);
  if (node_ != nullptr) {
    if (level == Status::OK) {
      node_->info(channel_status_.message);
    } else if (level == Status::WARN) {
      node_->warn(channel_status_.message);
    } else {
      node_->error(channel_status_.message);
    }
  }
  nav_state.set(kChannelDiagnostic, channel_status_);
  nav_state.add_to_group(kDiagnosticsGroup, kChannelDiagnostic);
}

std::optional<std::chrono::nanoseconds>
SafetySupervisor::heartbeat_period() const
{
  if (!heartbeat_out_) {
    return std::nullopt;
  }
  return nanoseconds(heartbeat_period_);
}

void
SafetySupervisor::beat(crom::Time now)
{
  if (!heartbeat_out_) {
    return;
  }
  heartbeat_.header.stamp = to_stamp(now);
  ++heartbeat_.sequence;
  // The worst since the heartbeat before.
  heartbeat_.rt_status = too_many_late_since_beat_ ? Heartbeat::RT_ERROR :
    late_since_beat_ ? Heartbeat::RT_LATE : Heartbeat::RT_OK;
  heartbeat_.late_cycles = late_cycles_;
  late_since_beat_ = false;
  too_many_late_since_beat_ = false;
  heartbeat_out_->set(heartbeat_);
}

double
SafetySupervisor::heartbeat_rate() const
{
  return heartbeat_out_ ? 1.0 / heartbeat_period_ : kIdleRate;
}

bool
SafetySupervisor::watch_rt_loop(NavState & nav_state, std::uint64_t late, std::uint64_t skipped)
{
  // The counters of a run start from zero: fewer than before are of another one.
  const bool now_late = late > late_cycles_;
  late_cycles_ = late;
  late_since_beat_ = late_since_beat_ || now_late;
  // One more cycle: too many late ones among the last, as CROM looks at them to stop.
  late_history_ = late_history_ << 1;
  late_history_[0] = now_late;
  const auto last = late_history_ << (late_history_.size() - late_cycles_window_);
  too_many_late_since_beat_ |= now_late && last.count() >= max_late_cycles_;
  // Nothing to report until something goes wrong; then, only changes.
  if (now_late == (rt_reported_ && rt_status_.level != Status::OK)) {
    return false;
  }
  rt_reported_ = true;
  rt_status_.level = now_late ? Status::WARN : Status::OK;
  // In memory reserved before: nothing is allocated in the real-time cycle.
  char message[kRtMessageSize];
  if (now_late) {
    std::snprintf(
      message, sizeof(message), "A real-time cycle ended late, more than %g periods after "
      "starting (%" PRIu64 " late and %" PRIu64 " skipped so far)", max_period_factor_, late,
      skipped);
  } else {
    std::snprintf(message, sizeof(message), "Real-time cycles on time");
  }
  rt_status_.message.assign(message);
  rt_status_.values.clear();
  nav_state.set(kRtDiagnostic, rt_status_);
  nav_state.add_to_group(kDiagnosticsGroup, kRtDiagnostic);
  return true;
}

std::chrono::nanoseconds
SafetySupervisor::rt_deadline(std::chrono::nanoseconds period) const
{
  return std::chrono::nanoseconds(
    std::llround(static_cast<double>(period.count()) * max_period_factor_));
}

std::string
SafetySupervisor::on_rt_loop_ended(NavState & nav_state, const crom::RunReport & rt)
{
  const bool stopped = rt.stop == crom::Stop::DeadlineMissed;
  const bool late = rt.deadline_misses > 0;
  // Nothing to report until something goes wrong; then, also that it is over, once.
  if (!stopped && !late && (!rt_reported_ || rt_status_.level == Status::OK)) {
    return "";
  }
  char factor[32];
  std::snprintf(factor, sizeof(factor), "%g", max_period_factor_);
  const std::string counted = std::to_string(rt.deadline_misses) + " late and " +
    std::to_string(rt.skipped) + " skipped of " + std::to_string(rt.steps) + " in this run";
  std::string message;
  if (stopped) {
    rt_status_.level = Status::ERROR;
    message = std::to_string(max_late_cycles_) + " of the last " +
      std::to_string(late_cycles_window_) + " real-time cycles ended late, more than " + factor +
      " periods after starting (" + counted + ")";
  } else if (late) {
    rt_status_.level = Status::WARN;
    message = std::string("Real-time cycles ended late, more than ") + factor +
      " periods after starting (" + counted + ")";
  } else {
    rt_status_.level = Status::OK;
    message = "Real-time cycles on time";
  }
  rt_reported_ = true;
  rt_status_.message = message;
  crom::diagnostic_msgs::msg::KeyValue late_cycles;
  late_cycles.key = "late_cycles";
  late_cycles.value = std::to_string(rt.deadline_misses);
  crom::diagnostic_msgs::msg::KeyValue skipped_cycles;
  skipped_cycles.key = "skipped_cycles";
  skipped_cycles.value = std::to_string(rt.skipped);
  rt_status_.values = {late_cycles, skipped_cycles};
  if (rt.allocations > 0) {
    // A step that allocates may be why: only if the program watches them, as system_main.
    crom::diagnostic_msgs::msg::KeyValue allocations;
    allocations.key = "allocations";
    allocations.value = std::to_string(rt.allocations);
    rt_status_.values.push_back(allocations);
  }

  if (node_ != nullptr) {
    if (stopped) {
      node_->error(message);
    } else if (late) {
      node_->warn(message);
    } else {
      node_->info(message);
    }
  }
  nav_state.set(kRtDiagnostic, rt_status_);
  nav_state.add_to_group(kDiagnosticsGroup, kRtDiagnostic);
  if (!stopped) {
    return "";
  }
  // The heartbeat ends with the loop: the last one says why.
  late_cycles_ = rt.deadline_misses;
  too_many_late_since_beat_ = true;
  if (node_ != nullptr) {
    beat(node_->now());
  }
  late_cycles_ = 0;  // The next run counts from zero.
  return (safety_mode_ ? "[safety.mode] " : "") + message;
}

bool
SafetySupervisor::check_pose_age(NavState & nav_state, crom::Time now)
{
  bool checked = false;
  bool finite = true;
  crom::Duration age;
  // Off, no localizer leaves a pose, or it is not localized yet (stamp 0): not checked.
  if (max_pose_age_ > 0.0 && nav_state.has(kRobotPose)) {
    // A reference, not a copy: nothing is allocated in the real-time cycle.
    const auto & pose = nav_state.get<crom::nav_msgs::msg::Odometry>(kRobotPose);
    const crom::Time stamp = to_time(pose.header.stamp);
    if (stamp.nanoseconds() != 0) {
      checked = true;
      age = now - stamp;
      const auto & p = pose.pose.pose;
      finite = std::isfinite(p.position.x) && std::isfinite(p.position.y) &&
        std::isfinite(p.position.z) && std::isfinite(p.orientation.x) &&
        std::isfinite(p.orientation.y) && std::isfinite(p.orientation.z) &&
        std::isfinite(p.orientation.w);
    }
  }
  // Not usable, either way.
  const bool stale = checked && (age > max_pose_age_limit_ || !finite);

  // Only in safety mode; and never left inhibited by a check that is not made any more.
  const bool inhibit = safety_mode_ && stale;
  const bool written = nav_state.has(kInhibitMotion);
  if (written ? nav_state.get<bool>(kInhibitMotion) != inhibit : safety_mode_.load()) {
    nav_state.set(kInhibitMotion, inhibit);
  }
  if (!checked) {
    return false;
  }
  // Nothing to report until something goes wrong; then, only changes.
  if (last_pose_stale_ ? *last_pose_stale_ == stale : !stale) {
    return false;
  }
  last_pose_stale_ = stale;

  // Written in a buffer and in memory reserved before: no allocation here either.
  char message[kPoseMessageSize];
  if (!stale) {
    std::snprintf(message, sizeof(message), "robot_pose up to date");
  } else if (finite) {
    std::snprintf(
      message, sizeof(message), "robot_pose is %g s old (safety.max_pose_age: %g s)%s",
      age.seconds(), max_pose_age_, safety_mode_ ? ": motion inhibited" : "");
  } else {
    std::snprintf(
      message, sizeof(message), "robot_pose is not finite%s",
      safety_mode_ ? ": motion inhibited" : "");
  }
  pose_status_.level = stale ? Status::ERROR : Status::OK;
  pose_status_.message.assign(message);
  if (node_ != nullptr) {
    if (stale) {
      node_->error(pose_status_.message);
    } else {
      node_->info(pose_status_.message);
    }
  }
  nav_state.set(kPoseDiagnostic, pose_status_);
  nav_state.add_to_group(kDiagnosticsGroup, kPoseDiagnostic);
  return true;
}

std::string
SafetySupervisor::get_configuration_hash() const
{
  std::lock_guard<std::mutex> lock(configuration_hash_mutex_);
  return configuration_hash_;
}

}  // namespace easynav::safety
