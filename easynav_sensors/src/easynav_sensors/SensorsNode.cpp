// Copyright 2025 Intelligent Robotics Lab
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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{

using namespace std::chrono_literals;

namespace
{

// The points of every sensor together are for looking at them, and written outside real
// time: a few readers, and a topic that grows to the cloud.
crom::Options perceptions_options()
{
  crom::Options options;
  options.max_readers = 2;
  return options;
}

// What it says of the sensors, in the NavState too, as every node of EasyNav.
const std::string kDiagnosticKey = "diagnostics.sensors";  // NOLINT(runtime/string)

}  // namespace

SensorsNode::SensorsNode(const NodeArguments & arguments)
: crom::Component("sensors_node", "/", arguments),
  percept_pub_(connect_out<crom::sensor_msgs::msg::PointCloud2>(
      "sensors_node/perceptions", perceptions_options())),
  tf_(tf())
{
  handler_loader_ = std::make_unique<pluginlib::ClassLoader<PerceptionHandler>>(
    "easynav_sensors", "easynav::PerceptionHandler");

  type_to_plugin_ = {
    {"sensor_msgs/msg/PointCloud2", "easynav_sensors/PointPerceptionHandler"},
    {"sensor_msgs/msg/LaserScan", "easynav_sensors/PointPerceptionHandler"},
    {"nav_msgs/msg/Odometry", "easynav_sensors/OdometryPerceptionHandler"},
  };
}

SensorsNode::~SensorsNode()
{
  release_handlers();
}

void
SensorsNode::release_handlers()
{
  handler_list_.clear();
}

bool
SensorsNode::on_transition(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure:
      return configure_or_undo([this] {return on_configure();}, [this] {on_cleanup();});
    case crom::Transition::Activate: return true;
    case crom::Transition::Deactivate: return true;
    case crom::Transition::Cleanup: return on_cleanup();
    // The error processing of ROS 2 (a fault): what was configured goes, as a cleanup.
    case crom::Transition::Error: return on_cleanup();
    case crom::Transition::Shutdown:
      on_cleanup();
      return true;
  }
  return false;
}

bool
SensorsNode::on_configure()
{
  const std::vector<std::string> sensors =
    param("sensors", std::vector<std::string>{}).get();
  forget_time_ = param("forget_time", 1.0).get();

  if (!std::isfinite(forget_time_) || forget_time_ <= 0.0) {
    error("Invalid parameter: forget_time = %f (> 0)", forget_time_);
    return false;
  }

  // Its keys, made before anything runs: what it says of the sensors, and what each one sees
  // (declared by its handler).
  NavState & nav_state = nav_state_.main();
  nav_state.declare<crom::diagnostic_msgs::msg::DiagnosticStatus>(kDiagnosticKey);
  nav_state.add_to_group("diagnostics", kDiagnosticKey);

  std::vector<std::shared_ptr<PerceptionHandler>> handlers;
  std::vector<InNavState> in_nav_state;
  // In the order the groups are first named, each with its sensors in the order of "sensors".
  std::vector<std::string> group_names;
  std::map<std::string, std::vector<std::string>> groups;
  for (const auto & sensor_id : sensors) {
    const std::string topic = param(sensor_id + ".topic", std::string()).get();
    const std::string msg_type = param(sensor_id + ".type", std::string()).get();
    std::string plugin = param(sensor_id + ".plugin", std::string()).get();

    // Auto-detect plugin from the built-in type→plugin table when not explicitly given.
    // An explicit 'plugin:' on one sensor never changes the default for other sensors.
    if (plugin.empty()) {
      auto it = type_to_plugin_.find(msg_type);
      if (it != type_to_plugin_.end()) {
        plugin = it->second;
        info(
          "Auto-detected plugin [%s] for sensor [%s] from type [%s]", plugin.c_str(),
          sensor_id.c_str(), msg_type.c_str());
      }
    }

    if (plugin.empty()) {
      error(
        "Cannot configure sensor [%s]: no 'plugin' parameter and type [%s] is not recognized. "
        "Add 'plugin: <plugin_name>' to the sensor parameters.", sensor_id.c_str(),
        msg_type.c_str());
      return false;
    }

    // Load the handler plugin for this sensor
    std::shared_ptr<PerceptionHandler> handler;
    try {
      handler = handler_loader_->createSharedInstance(plugin);
      handler->initialize(*this, sensor_id, nav_state);
    } catch (const std::exception & ex) {
      error(
        "Failed to load perception handler plugin [%s] for sensor [%s]: %s", plugin.c_str(),
        sensor_id.c_str(), ex.what());
      return false;
    }

    const std::string group = param(sensor_id + ".group", std::string()).get();
    InNavState entry;
    entry.required = param(sensor_id + ".required", false).get();
    in_nav_state.push_back(entry);
    handlers.push_back(handler);
    // Store group only if specified (if param exists)
    if (!group.empty()) {
      // TODO(butakus): This assumes that the handler uses the sensor name to write in the
      // NavState and it assumes it sets only one value
      if (groups.find(group) == groups.end()) {group_names.push_back(group);}
      groups[group].emplace_back(handler->get_sensor_name());
    }

    info(
      "Configured sensor [%s] with plugin [%s] on topic [%s] in group [%s]", sensor_id.c_str(),
      plugin.c_str(), topic.c_str(), group.c_str());
  }

  // All of them, or none: a sensor that cannot be read leaves nothing half configured.
  handler_list_ = std::move(handlers);
  // Preallocated: checked every RT cycle.
  data_states_.assign(handler_list_.size(), DataState::NO_DATA);
  data_age_reported_ = false;
  diagnostics_.emplace(*this);
  in_nav_state_ = std::move(in_nav_state);

  // The groups of the NavState: in a transition, when no step reads them.
  for (const auto & group : group_names) {
    info("Initializing sensor group [%s] in NavState", group.c_str());
    nav_state.set_group(group, groups[group]);
  }
  groups_ = std::move(group_names);

  return true;
}

crom::Inputs
SensorsNode::inputs()
{
  crom::Inputs inputs;
  for (const auto & handler : handler_list_) {
    handler->add_inputs(inputs);
  }
  return inputs;
}

std::shared_ptr<PerceptionBase>
SensorsNode::get_perception(const std::string & sensor)
{
  for (const auto & handler : handler_list_) {
    if (handler->get_sensor_name() == sensor) {return handler->get_perception();}
  }
  return nullptr;
}

bool
SensorsNode::on_cleanup()
{
  // What it left in the NavState is of nobody now: not valid, and in no group.
  NavState & nav_state = nav_state_.main();
  for (std::size_t i = 0; i < handler_list_.size() && i < in_nav_state_.size(); ++i) {
    if (!in_nav_state_[i].valid) {continue;}
    try {
      handler_list_[i]->set_perception(nav_state, false);
    } catch (const std::exception & e) {
      error(
        "The perception of [%s] could not be withdrawn from the NavState: %s",
        handler_list_[i]->get_sensor_name().c_str(), e.what());
    }
  }
  for (const auto & group : groups_) {
    nav_state.set_group(group, {});
  }
  groups_.clear();
  in_nav_state_.clear();
  release_handlers();
  return true;
}

bool
SensorsNode::cycle_rt(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin_rt();
  // The handlers are not run through a method base: the cycle of this step, for them.
  const CycleInProgress in_progress(cycle);
  if (in_nav_state_.size() != handler_list_.size()) {
    return false;  // Reconfiguring.
  }

  // The list only changes in transitions, never during a step (CROM D-87): used in place,
  // without a lock or a copy.
  bool news = false;
  for (std::size_t i = 0; i < handler_list_.size(); ++i) {
    const bool arrived = handler_list_[i]->cycle_rt(cycle);
    in_nav_state_[i].arrived = arrived;
    news = news || (arrived && handler_list_[i]->triggers());
  }

  check_data_age(handler_list_, nav_state, cycle.now());
  set_perceptions(handler_list_, nav_state);
  if (diagnostics_) {
    // What changed, and everything again every second for who arrives later.
    diagnostics_->publish(cycle.now());
  }
  return news;
}

void
SensorsNode::set_perceptions(
  const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state)
{
  if (in_nav_state_.size() != handlers.size() || data_states_.size() != handlers.size()) {
    return;  // Reconfiguring.
  }
  // A required sensor without recent data: no perception is usable, and they age.
  bool usable = true;
  for (std::size_t i = 0; i < handlers.size(); ++i) {
    if (in_nav_state_[i].required && data_states_[i] != DataState::FRESH) {
      static crom::Throttle rarely(std::chrono::seconds(1));
      if (rarely()) {
        error(
          "Required sensor [%s] has no recent data: no perception is published",
          handlers[i]->get_sensor_name().c_str());
      }
      usable = false;
      break;
    }
  }
  for (std::size_t i = 0; i < handlers.size(); ++i) {
    InNavState & entry = in_nav_state_[i];
    const auto perception = handlers[i]->get_perception();
    const bool valid = usable && perception && perception->valid;
    // New data, while it may be used; or what was left says valid and it is not, or back.
    if (!(entry.arrived && usable) && valid == entry.valid) {
      continue;
    }
    try {
      handlers[i]->set_perception(nav_state, usable);
      entry.valid = valid;
    } catch (const std::exception & e) {
      // A key of another type, or of another writer: said, and the other sensors go on.
      static crom::Throttle rarely(std::chrono::seconds(5));
      if (rarely()) {
        error(
          "The perception of [%s] could not be left in the NavState: %s",
          handlers[i]->get_sensor_name().c_str(), e.what());
      }
    }
  }
}

void
SensorsNode::check_data_age(
  const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state,
  crom::Time now)
{
  if (data_states_.size() != handlers.size()) {
    return;  // Reconfiguring.
  }

  const crom::Duration forget = crom::Duration::from_seconds(forget_time_);
  // Hours away is no sensor late: the stamps and this time are of different clocks.
  constexpr crom::Duration kHour {std::chrono::hours(1)};
  bool changed = !data_age_reported_;
  bool other_clock = false;

  for (std::size_t i = 0; i < handlers.size(); ++i) {
    const auto perception = handlers[i]->get_perception();
    if (!perception) {
      continue;  // A handler that does not expose its perception is not checked.
    }

    DataState state = DataState::FRESH;
    const crom::Duration age = now - perception->stamp;
    if (perception->stamp == crom::Time() && !perception->valid) {
      state = DataState::NO_DATA;
    } else if (age > forget || age < -forget) {
      // Old, or stamped ahead of now: nothing uses it until new data arrives.
      perception->valid = false;
      state = DataState::STALE;
      other_clock = other_clock || age > kHour || age < -kHour;
    } else if (!perception->valid) {
      state = DataState::STALE;
    }

    if (state != data_states_[i]) {
      data_states_[i] = state;
      changed = true;
    }
  }

  if (other_clock != other_clock_) {
    other_clock_ = other_clock;
    changed = true;
  }
  if (changed) {
    report_data_age(handlers, nav_state);
  }
}

void
SensorsNode::report_data_age(
  const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state)
{
  using crom::diagnostic_msgs::msg::DiagnosticStatus;
  data_age_reported_ = true;

  std::string no_data, stale;
  for (std::size_t i = 0; i < handlers.size(); ++i) {
    if (data_states_[i] == DataState::FRESH) {continue;}
    auto & list = data_states_[i] == DataState::NO_DATA ? no_data : stale;
    list += (list.empty() ? "" : ", ") + handlers[i]->get_sensor_name();
  }

  DiagnosticStatus status;
  status.name = "sensors";
  status.hardware_id = name();
  if (no_data.empty() && stale.empty()) {
    status.level = DiagnosticStatus::OK;
    status.message = "Sensor data up to date";
  } else {
    status.level = DiagnosticStatus::WARN;
    if (!stale.empty()) {
      status.message = "No data for more than " + std::to_string(forget_time_) + " s from: " +
        stale;
      if (other_clock_) {
        status.message += " (stamped hours away from now: the stamps and the time of the "
          "domain are of different clocks; is it the simulator's? is /clock published? crom clock)";
      }
    }
    if (!no_data.empty()) {
      status.message += (status.message.empty() ? "" : "; ") + std::string("No data yet from: ") +
        no_data;
    }
    warn(status.message);
  }
  crom::diagnostic_msgs::msg::KeyValue stale_kv;
  stale_kv.key = "stale";
  stale_kv.value = stale;
  status.values.push_back(stale_kv);
  crom::diagnostic_msgs::msg::KeyValue no_data_kv;
  no_data_kv.key = "no_data";
  no_data_kv.value = no_data;
  status.values.push_back(no_data_kv);

  if (diagnostics_) {
    diagnostics_->report(status);
  }
  // In the NavState too, as every node of EasyNav leaves its diagnostics.
  nav_state.set(kDiagnosticKey, status);
}

void
SensorsNode::cycle(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin();
  // The points of every sensor together, only while somebody looks.
  if (percept_pub_.readers() == 0) {
    return;
  }
  // The values in the NavState themselves, not copies: still until the next cycle.
  const PointPerceptions & points_perceptions = fused_reader_.read(nav_state);
  if (points_perceptions.empty()) {
    return;
  }

  // Where what each sensor saw at its stamp is at the instant of the newest of them.
  crom::Time newest;
  for (const auto & perception : points_perceptions) {
    if (perception && perception->valid && !perception->data.empty() &&
      perception->stamp > newest)
    {
      newest = perception->stamp;
    }
  }
  PointPerceptionsOpsView fused_view(points_perceptions);
  const auto & tf_info = get_tf_info();
  const std::string & robot_footprint_frame = tf_info.robot_footprint_frame;
  fused_view.fuse_at(tf_, robot_footprint_frame, newest, tf_info.odom_frame);

  auto fused_points = fused_view.as_points();
  // Skip empty point clouds
  if (fused_points.empty()) {
    return;
  }

  auto msg = points_to_rosmsg(fused_points);
  msg.header.frame_id = robot_footprint_frame;
  msg.header.stamp = to_stamp(newest != crom::Time() ? newest : cycle.now());

  try {
    percept_pub_.set(msg);
  } catch (const crom::Error & e) {
    // Said, and the sensors go on.
    static crom::Throttle rarely(5s);
    if (rarely()) {
      warn("The perceptions could not be published: %s", e.what());
    }
  }
}

}  // namespace easynav
