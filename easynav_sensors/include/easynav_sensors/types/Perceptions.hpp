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

/// \file
/// \brief Defines data structures and utilities for representing and processing sensor perceptions.
///
/// This file provides common interfaces for sensor perception handling:
/// - `PerceptionBase`: base class for sensor data.
/// - `PerceptionPtr`: utility for holding perception state and its subscription.
/// - `get_perceptions`: helper to extract typed collections from a heterogeneous container.
/// - `PerceptionHandler`: abstract base class for group-specific sensor handlers (pluginlib
///   plugin).

#ifndef EASYNAV_SENSORS__TYPES__PERCEPTIONS_HPP_
#define EASYNAV_SENSORS__TYPES__PERCEPTIONS_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "crom/crom.hpp"

namespace easynav
{

// Forward declaration needed by PerceptionPtr.
class PerceptionHandler;

/// \class PerceptionBase
/// \brief Abstract base class for representing a single sensor perception.
///
/// Contains common metadata (timestamp, frame ID, validity flags) that all perception types share.
class PerceptionBase
{
public:
  virtual ~PerceptionBase() = default;

  /// \brief When the perception was taken: time of the domain (zero: never).
  crom::Time stamp;

  /// \brief Coordinate frame associated with the perception.
  std::string frame_id;

  /// \brief Whether the perception holds usable data: set with new data, cleared by SensorsNode
  /// once it is older than "forget_time".
  bool valid = false;

  /// \brief Whether the data has changed since the last observation.
  bool new_data = false;
};

/// \typedef PerceptionBasePtr
/// \brief Shared pointer alias to \ref PerceptionBase.
using PerceptionBasePtr = std::shared_ptr<PerceptionBase>;


/// \brief Extracts a homogeneous collection of perceptions of type \p T from a heterogeneous
/// vector.
///
/// This helper iterates the input vector of \ref PerceptionBasePtr and attempts a
/// `std::dynamic_pointer_cast<T>` and includes only those perceptions that match (homogeneous
/// view).
///
/// \tparam T Target perception type. Must inherit from \ref PerceptionBase. Defaults to
/// \ref PerceptionBase.
/// \param src Source vector containing pointers to heterogeneous perceptions (
/// \ref PerceptionBasePtr ).
/// \return A vector of `std::shared_ptr<T>` containing the matching perceptions, in the same order
/// as \p src.
template<typename T = PerceptionBase>
inline std::vector<std::shared_ptr<T>>
get_perceptions(const std::vector<PerceptionBasePtr> & src)
{
  static_assert(
    std::is_base_of_v<PerceptionBase, T>,
    "T must inherit from PerceptionBase");

  std::vector<std::shared_ptr<T>> out;
  out.reserve(src.size());

  for (const auto & perception : src) {
    if (!perception) {continue;}
    // Homogeneous by derived type: include only successful casts
    if (auto p = std::dynamic_pointer_cast<T>(perception)) {
      out.push_back(std::move(p));
    }
  }
  return out;
}


/// \class PerceptionHandler
/// \brief Abstract base class for pluginlib-based sensor perception handlers.
///
/// Each handler is responsible for a single sensor input (e.g., "lidar_center", "image_color",
/// "imu_0"). Concrete handlers are registered as pluginlib plugins and loaded at runtime. A user
/// can implement a new sensor input handler by deriving from this class and registering it as a
/// plugin in the corresponding package's plugin XML file. The handler is the owner of the sensor
/// data. It is also responsible for reserving memory to hold the sensor data and must keep the data
/// address consistent during the whole execution. Its perception (get_perception()) is what the
/// sensors node publishes.
class PerceptionHandler
{
public:
  virtual ~PerceptionHandler() = default;

  /// \brief Initializes the handler with the component of the sensors node and its name.
  ///
  /// Must be called once before any other method. Delegates to \ref on_initialize for
  /// subclass-specific setup.
  ///
  /// \param component The component of the sensors node. It outlives the handler.
  /// \param sensor_name Name of the sensor (used as parameter namespace prefix).
  void initialize(crom::Component & component, const std::string & sensor_name)
  {
    component_ = &component;
    sensor_name_ = sensor_name;
    triggers_ = parameter("trigger", true);
    on_initialize();
  }

  /// \brief Optional post-initialization hook for subclasses.
  /// Here, the handler must reserve memory to store the perception data and open the
  /// input it reads the sensor from.
  virtual void on_initialize() {}

  /// @brief Run one real-time sensor processing cycle.
  /// Called by the SensorsNode in each of its real-time cycles. Here the handler reads its
  /// input (there are no callbacks: what arrived is looked at now) and updates its
  /// perception (get_perception()).
  ///
  /// @param cycle The cycle it runs in.
  /// @return Whether its perception has new data since the cycle before: what makes the
  /// localizer and the controller run at once instead of waiting for their rate (unless
  /// "<sensor>.trigger" is false: see triggers()).
  virtual bool cycle_rt([[maybe_unused]] crom::Cycle & cycle)
  {
    return false;
  }

  /// \brief Whether new data of this sensor makes the localizer and the controller run at
  /// once ("<sensor>.trigger", true by default). False for a sensor so fast that it would
  /// drag them to its rate, or whose data does not matter to them.
  [[nodiscard]] bool triggers() const {return triggers_;}

  /// \brief Returns the sensor name provided during \ref initialize.
  const std::string & get_sensor_name() const {return sensor_name_;}

  /// \brief The perception this handler keeps up to date, or nullptr. SensorsNode invalidates it
  /// once it is older than "forget_time"; the handler validates it again with new data.
  virtual std::shared_ptr<PerceptionBase> get_perception() const {return nullptr;}

protected:
  /// \brief The component of the sensors node.
  crom::Component & get_component() const {return *component_;}

  /// \brief Parameter "<sensor>.<name>" of the sensors node.
  template<typename T>
  T parameter(const std::string & name, const T & default_value)
  {
    return get_component().param(sensor_name_ + "." + name, default_value).get();
  }

  std::string parameter(const std::string & name, const char * default_value)
  {
    return parameter<std::string>(name, default_value);
  }

  crom::Component * component_ {nullptr};
  bool triggers_ {true};

  /// \brief Name of the sensor (used as YAML parameter namespace prefix).
  std::string sensor_name_;
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__TYPES__PERCEPTIONS_HPP_
