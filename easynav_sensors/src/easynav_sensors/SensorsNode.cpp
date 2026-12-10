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

#include <chrono>
#include <cmath>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{

using namespace std::chrono_literals;

namespace
{

// The points of every sensor together are for looking at them: a few readers, and room
// for the cloud of a camera.
crom::Options perceptions_options()
{
  crom::Options options = crom::Options::with_capacity(8 * 1024 * 1024).as_fixed();
  options.max_readers = 2;
  return options;
}

}  // namespace

SensorsNode::SensorsNode(const NodeArguments & arguments)
: crom::Component(make_component("sensors_node", arguments)),
  percept_pub_(connect_out<sensor_msgs::msg::PointCloud2>(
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
  {
    std::lock_guard<std::mutex> lock(handler_list_mutex_);
    handler_list_.clear();
  }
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

  std::vector<std::shared_ptr<PerceptionHandler>> handlers;
  std::vector<bool> required;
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
      handler->initialize(*this, sensor_id);
    } catch (const std::exception & ex) {
      error(
        "Failed to load perception handler plugin [%s] for sensor [%s]: %s", plugin.c_str(),
        sensor_id.c_str(), ex.what());
      return false;
    }

    const std::string group = param(sensor_id + ".group", std::string()).get();
    required.push_back(param(sensor_id + ".required", false).get());
    handlers.push_back(handler);

    info(
      "Configured sensor [%s] with plugin [%s] on topic [%s] in group [%s]", sensor_id.c_str(),
      plugin.c_str(), topic.c_str(), group.c_str());
  }

  // All of them, or none: a sensor that cannot be read leaves nothing half configured.
  {
    std::lock_guard<std::mutex> lock(handler_list_mutex_);
    handler_list_ = std::move(handlers);
    // Preallocated: checked every RT cycle.
    data_states_.assign(handler_list_.size(), DataState::NO_DATA);
    data_age_reported_ = false;
    diagnostics_.emplace(
      connect_out<diagnostic_msgs::msg::DiagnosticArray>("diagnostics"));
    // A writer of its own for each sensor of points, on the topic of its group.
    perception_outs_.clear();
    perception_outs_.resize(handler_list_.size());
    published_stamps_.assign(handler_list_.size(), -1);
    published_empty_.assign(handler_list_.size(), false);
    required_ = std::move(required);
    for (std::size_t i = 0; i < handler_list_.size(); ++i) {
      if (!std::dynamic_pointer_cast<PointPerception>(handler_list_[i]->get_perception())) {
        continue;
      }
      const std::string group =
        param(handler_list_[i]->get_sensor_name() + ".group", std::string()).get();
      perception_outs_[i].emplace(
        connect_out<sensor_msgs::msg::PointCloud2>(
          group.empty() ? std::string(kPointPerceptionsTopic) : "perceptions/" + group,
          crom::Options::with_capacity(PointPerceptionHandler::kCloudCapacity).as_fixed()));
    }
  }
  // One reader per topic of perceptions, for the fused points.
  std::set<std::string> topics;
  for (const auto & out : perception_outs_) {
    if (out) {topics.insert(out->topic());}
  }
  {
    std::lock_guard<std::mutex> lock(fused_readers_mutex_);
    fused_readers_.clear();
    for (const auto & topic : topics) {
      fused_readers_.emplace_back(*this, topic);
    }
  }

  return true;
}

std::shared_ptr<PerceptionBase>
SensorsNode::get_perception(const std::string & sensor)
{
  std::lock_guard<std::mutex> lock(handler_list_mutex_);
  for (const auto & handler : handler_list_) {
    if (handler->get_sensor_name() == sensor) {return handler->get_perception();}
  }
  return nullptr;
}

bool
SensorsNode::on_cleanup()
{
  release_handlers();
  std::lock_guard<std::mutex> lock(fused_readers_mutex_);
  fused_readers_.clear();
  return true;
}

void
SensorsNode::cycle_rt(crom::Cycle & cycle)
{
  // Copy the list so handlers stay alive for this call even if on_cleanup()
  // clears handler_list_ right after we release the lock.
  std::vector<std::shared_ptr<PerceptionHandler>> handlers;
  {
    std::lock_guard<std::mutex> lock(handler_list_mutex_);
    handlers = handler_list_;
  }

  for (auto & handler : handlers) {
    handler->cycle_rt(cycle);
  }

  check_data_age(handlers, cycle.now_ns());
  publish_perceptions(handlers);
}

void
SensorsNode::publish_perceptions(const std::vector<std::shared_ptr<PerceptionHandler>> & handlers)
{
  if (perception_outs_.size() != handlers.size() || required_.size() != handlers.size() ||
    data_states_.size() != handlers.size())
  {
    return;  // Reconfiguring.
  }
  // A required sensor without recent data: nothing is published, so that the perceptions age.
  for (std::size_t i = 0; i < handlers.size(); ++i) {
    if (required_[i] && data_states_[i] != DataState::FRESH) {
      static crom::Throttle rarely(std::chrono::seconds(1));
      if (rarely()) {
        error(
          "Required sensor [%s] has no recent data: no perception is published",
          handlers[i]->get_sensor_name().c_str());
      }
      return;
    }
  }
  for (std::size_t i = 0; i < handlers.size(); ++i) {
    if (!perception_outs_[i]) {continue;}
    const auto perception = std::dynamic_pointer_cast<PointPerception>(
      handlers[i]->get_perception());
    if (!perception) {continue;}
    try {
      if (perception->valid && perception->stamp != published_stamps_[i]) {
        perception_outs_[i]->set(perception_to_rosmsg(*perception));
        published_stamps_[i] = perception->stamp;
        published_empty_[i] = false;
      } else if (!perception->valid && !published_empty_[i] && published_stamps_[i] >= 0) {
        // Grown old: its points are not used any more.
        sensor_msgs::msg::PointCloud2 empty = points_to_rosmsg({});
        empty.header.frame_id = perception->frame_id;
        empty.header.stamp = to_stamp(perception->stamp);
        perception_outs_[i]->set(empty);
        published_empty_[i] = true;
      }
    } catch (const crom::Error & e) {
      // More points than reserved: the consumers keep the last ones until the next fits.
      static crom::Throttle rarely(std::chrono::seconds(5));
      if (rarely()) {
        error(
          "The perception of [%s] could not be published: %s",
          handlers[i]->get_sensor_name().c_str(), e.what());
      }
    }
  }
}

void
SensorsNode::check_data_age(
  const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, std::int64_t now_ns)
{
  if (data_states_.size() != handlers.size()) {
    return;  // Reconfiguring.
  }

  const std::int64_t forget_ns = from_seconds(forget_time_);
  // Hours away is no sensor late: the stamps and this time are of different clocks.
  constexpr std::int64_t kHour = 3600LL * 1000000000LL;
  bool changed = !data_age_reported_;
  bool other_clock = false;

  for (std::size_t i = 0; i < handlers.size(); ++i) {
    const auto perception = handlers[i]->get_perception();
    if (!perception) {
      continue;  // A handler that does not expose its perception is not checked.
    }

    DataState state = DataState::FRESH;
    const std::int64_t age = now_ns - perception->stamp;
    if (perception->stamp == 0 && !perception->valid) {
      state = DataState::NO_DATA;
    } else if (age > forget_ns || age < -forget_ns) {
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
    report_data_age(handlers);
  }
}

void
SensorsNode::report_data_age(
  const std::vector<std::shared_ptr<PerceptionHandler>> & handlers)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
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
  diagnostic_msgs::msg::KeyValue stale_kv;
  stale_kv.key = "stale";
  stale_kv.value = stale;
  status.values.push_back(stale_kv);
  diagnostic_msgs::msg::KeyValue no_data_kv;
  no_data_kv.key = "no_data";
  no_data_kv.value = no_data;
  status.values.push_back(no_data_kv);

  if (diagnostics_) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = to_stamp(now_ns());
    array.status.push_back(status);
    diagnostics_->set(array);
  }
}

void
SensorsNode::cycle(crom::Cycle & cycle)
{
  // The points of every sensor together, only while somebody looks.
  if (percept_pub_.readers() == 0) {
    return;
  }
  // As published: copies of their own, and the empty ones of sensors grown old left out.
  PointPerceptions points_perceptions;
  {
    std::lock_guard<std::mutex> lock(fused_readers_mutex_);
    for (auto & reader : fused_readers_) {
      for (const auto & perception : reader.read(cycle.now_ns())) {
        if (perception && !perception->data.empty()) {points_perceptions.push_back(perception);}
      }
    }
  }
  if (points_perceptions.empty()) {
    return;
  }

  PointPerceptionsOpsView fused_view(std::move(points_perceptions));
  const std::string robot_footprint_frame = get_tf_info().robot_footprint_frame;
  fused_view.fuse(tf_, robot_footprint_frame);

  auto fused_points = fused_view.as_points();
  // Skip empty point clouds
  if (fused_points.empty()) {
    return;
  }

  auto msg = points_to_rosmsg(fused_points);
  msg.header.frame_id = robot_footprint_frame;
  const auto & percs = fused_view.get_perceptions();
  msg.header.stamp = to_stamp(!percs.empty() && percs[0] ? percs[0]->stamp : cycle.now_ns());

  try {
    percept_pub_.set(msg);
  } catch (const crom::Error & e) {
    // Too many points for what was reserved: said, and the sensors go on.
    static crom::Throttle rarely(5s);
    if (rarely()) {
      warn("The perceptions could not be published: %s", e.what());
    }
  }
}

}  // namespace easynav
