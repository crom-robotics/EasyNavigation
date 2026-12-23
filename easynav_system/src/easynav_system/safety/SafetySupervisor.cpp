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

#include <cmath>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "easynav_system/RealTime.hpp"
#include "easynav_system/safety/SafetySupervisor.hpp"

namespace easynav::safety
{

namespace
{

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
  }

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

  // Saved and published, to see what differs when two fingerprints do.
  const auto path =
    (std::filesystem::path(log_directory()) / dump_file_name(namespace_, hash)).string();
  const auto error = save_dump(dump, path);
  if (configuration_out_) {
    crom::std_msgs::msg::String msg;
    msg.data = "# SHA-256: " + hash + "\n" + dump;
    configuration_out_->set(msg);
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

std::string
SafetySupervisor::get_configuration_hash() const
{
  std::lock_guard<std::mutex> lock(configuration_hash_mutex_);
  return configuration_hash_;
}

}  // namespace easynav::safety
