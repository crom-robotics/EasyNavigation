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
/// - `get_by_type`, `get_no_group`, `get_group`, `PerceptionsReader`: the perceptions a reader
///   finds in the NavState, without copies.
/// - `PerceptionHandler`: abstract base class for group-specific sensor handlers (pluginlib
///   plugin).

#ifndef EASYNAV_SENSORS__TYPES__PERCEPTIONS_HPP_
#define EASYNAV_SENSORS__TYPES__PERCEPTIONS_HPP_

#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"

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


/// \typedef PerceptionsOf
/// \brief Perceptions of type \p T read from the NavState. Each pointer is the value in the
/// NavState itself, not a copy and not owned: good until the next `begin_cycle()` of the view
/// it was read with (the end of the update of a plugin), and never to be changed.
template<typename T>
using PerceptionsOf = std::vector<std::shared_ptr<const T>>;

namespace detail
{

/// \brief Which perceptions of the NavState are asked for.
enum class PerceptionsScope : std::uint8_t {BY_TYPE, NO_GROUP, GROUP};

/// \brief The keys of the perceptions of type \p T in \p scope, as the NavState is now: those
/// declared, with data or not yet.
template<typename T>
std::vector<std::string> perception_keys(
  const NavState & nav_state, PerceptionsScope scope, const std::string & group)
{
  std::vector<std::string> keys = nav_state.keys_of<T>();  // Sorted.
  if (scope == PerceptionsScope::BY_TYPE) {
    return keys;
  }
  const auto is_key = [&keys](const std::string & key) {
      return std::binary_search(keys.begin(), keys.end(), key);
    };
  if (scope == PerceptionsScope::GROUP) {
    // In the order of the group.
    std::vector<std::string> members = nav_state.get_group_keys(group);
    members.erase(
      std::remove_if(
        members.begin(), members.end(), [&](const std::string & key) {return !is_key(key);}),
      members.end());
    return members;
  }
  for (const std::string & name : nav_state.get_group_names()) {
    for (const std::string & member : nav_state.get_group_keys(name)) {
      keys.erase(std::remove(keys.begin(), keys.end(), member), keys.end());
    }
  }
  return keys;
}

/// \brief The values of \p keys (of type \p T) in \p out, without copies. A sensor without
/// data yet has no value: it is not there.
template<typename T>
void perceptions_at(
  const NavState & nav_state, const std::vector<std::string> & keys, PerceptionsOf<T> & out)
{
  out.clear();
  for (const std::string & key : keys) {
    if (!nav_state.has(key)) {continue;}
    // An owner of nothing: the value stays where it is, in the NavState.
    out.emplace_back(std::shared_ptr<void>(), &nav_state.get<T>(key));
  }
}

template<typename T>
PerceptionsOf<T> perceptions_in(
  const NavState & nav_state, PerceptionsScope scope, const std::string & group = "")
{
  PerceptionsOf<T> out;
  perceptions_at(nav_state, perception_keys<T>(nav_state, scope, group), out);
  return out;
}

}  // namespace detail

/// \brief Every perception of type \p T in the NavState, whatever its group, sorted by key.
/// \see PerceptionsOf for how long they are good; PerceptionsReader for real-time code.
template<typename T>
PerceptionsOf<T> get_by_type(const NavState & nav_state)
{
  return detail::perceptions_in<T>(nav_state, detail::PerceptionsScope::BY_TYPE);
}

/// \brief The perceptions of type \p T of the sensors in no group ("<sensor>.group" not
/// given), sorted by key.
template<typename T>
PerceptionsOf<T> get_no_group(const NavState & nav_state)
{
  return detail::perceptions_in<T>(nav_state, detail::PerceptionsScope::NO_GROUP);
}

/// \brief The perceptions of type \p T of the sensors of \p group ("<sensor>.group"), in the
/// order of "sensors". None if there is no such group, or no sensor of it has data yet.
template<typename T>
PerceptionsOf<T> get_group(const NavState & nav_state, const std::string & group)
{
  return detail::perceptions_in<T>(nav_state, detail::PerceptionsScope::GROUP, group);
}

/// \brief The value of type \p T of \p key alone, as a list of one: for code that works on
/// lists whether it has one sensor or a group. None if nobody set the key or it is of
/// another type (the name of a group is no key).
template<typename T>
PerceptionsOf<T> get_to_vector(const NavState & nav_state, const std::string & key)
{
  PerceptionsOf<T> out;
  try {
    out.emplace_back(std::shared_ptr<void>(), &nav_state.get<T>(key));
  } catch (const std::runtime_error &) {
    // Not there, or not a T: nothing.
  }
  return out;
}

/**
 * \class PerceptionsReader
 * \brief The perceptions of type \p T a plugin reads from the NavState in every update: a
 * member of the plugin, asked with read() in each one.
 *
 *     PointPerceptionsReader points_;              // Sensors in no group.
 *     PointPerceptionsReader front_ {"front"};     // Sensors of the group "front".
 *     ...
 *     const PointPerceptions & perceptions = points_.read(nav_state);
 *
 * What read() gives is what get_no_group() / get_group() / get_by_type() give, without their
 * cost: the list has room for every key, and which keys there are (that takes the lock of the
 * NavState and makes a list) is looked up again only when a key or a group of the NavState is
 * new, which is never while EasyNav runs (NavState::declare()). So a read allocates nothing,
 * also when a sensor gets its first data: what a real-time update needs.
 */
template<typename T>
class PerceptionsReader
{
public:
  /// \brief The perceptions of the sensors in no group.
  PerceptionsReader() = default;

  /// \brief The perceptions of the sensors of \p group; of those in no group if it is empty.
  explicit PerceptionsReader(std::string group)
  : scope_(group.empty() ? detail::PerceptionsScope::NO_GROUP : detail::PerceptionsScope::GROUP),
    group_(std::move(group))
  {
  }

  /// \brief Every perception of the type, whatever its group.
  [[nodiscard]] static PerceptionsReader by_type()
  {
    PerceptionsReader reader;
    reader.scope_ = detail::PerceptionsScope::BY_TYPE;
    return reader;
  }

  /// \brief The perceptions as \p nav_state has them in this cycle. \see PerceptionsOf.
  const PerceptionsOf<T> & read(const NavState & nav_state)
  {
    // Taken before looking: a key made meanwhile is looked up again in the next read.
    const std::uint64_t version = nav_state.keys_version();
    if (!keys_version_ || *keys_version_ != version) {
      keys_ = detail::perception_keys<T>(nav_state, scope_, group_);
      keys_version_ = version;
      perceptions_.reserve(keys_.size());
      nav_state.prepare(keys_);
    }
    detail::perceptions_at(nav_state, keys_, perceptions_);
    return perceptions_;
  }

private:
  detail::PerceptionsScope scope_ {detail::PerceptionsScope::NO_GROUP};
  std::string group_;
  std::vector<std::string> keys_;
  // The keys_version() of the NavState the keys were looked up at; none yet.
  std::optional<std::uint64_t> keys_version_;
  PerceptionsOf<T> perceptions_;
};


/// \class PerceptionHandler
/// \brief Abstract base class for pluginlib-based sensor perception handlers.
///
/// Each handler is responsible for a single sensor input (e.g., "lidar_center", "image_color",
/// "imu_0"). Concrete handlers are registered as pluginlib plugins and loaded at runtime. A user
/// can implement a new sensor input handler by deriving from this class and registering it as a
/// plugin in the corresponding package's plugin XML file. The handler is the owner of the sensor
/// data. It is also responsible for reserving memory to hold the sensor data and must keep the data
/// address consistent during the whole execution. Its perception (get_perception()) is its own:
/// what the rest of EasyNav reads is the value set_perception() leaves in the NavState, a new
/// one each time, never changed afterwards.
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
  /// \param nav_state The NavState as the sensors node configures: where the handler
  /// declares the keys it writes (declare()).
  void initialize(
    crom::Component & component, const std::string & sensor_name, NavState & nav_state)
  {
    component_ = &component;
    sensor_name_ = sensor_name;
    triggers_ = parameter("trigger", true);
    // Only while it initializes, even if it throws.
    configuring_ = &nav_state;
    struct Done
    {
      NavState * & configuring;
      ~Done() {configuring = nullptr;}
    } done {configuring_};
    on_initialize();
  }

  /// \brief The same, alone (a test): it declares its keys in a NavState of its own.
  void initialize(crom::Component & component, const std::string & sensor_name)
  {
    NavState own;
    initialize(component, sensor_name, own);
  }

  /// \brief Optional post-initialization hook for subclasses.
  /// Here, the handler must reserve memory to store the perception data, open the input it
  /// reads the sensor from, and declare the keys set_perception() writes (declare()).
  virtual void on_initialize() {}

  /// \brief Adds the inputs it reads its sensor from, once opened (on_initialize()): what
  /// wakes the system when new data comes (CROM D-162).
  virtual void add_inputs([[maybe_unused]] crom::Inputs & inputs) {}

  /// @brief Run one real-time sensor processing cycle.
  /// Called by the SensorsNode in each of its real-time cycles. Here the handler reads its
  /// input (there are no callbacks: what arrived is looked at now) and updates its
  /// perception (get_perception()). The node then has it left in the NavState
  /// (set_perception()).
  ///
  /// @param cycle The cycle it runs in.
  /// @return Whether its perception has new data since the cycle before: what makes the
  /// localizer and the controller run at once instead of waiting for their rate (unless
  /// "<sensor>.trigger" is false: see triggers()).
  virtual bool cycle_rt([[maybe_unused]] crom::Cycle & cycle)
  {
    return false;
  }

  /// \brief Leaves its perception, as it is now, in the NavState: a new value under its key
  /// (the name of the sensor, unless the handler says otherwise). Called by the SensorsNode in
  /// its real-time cycle when the handler has new data, and when what may be used of it
  /// changes: so, by value (`nav_state.set(key, value)`), which allocates nothing once warm.
  ///
  /// \param nav_state The NavState, as the real-time cycle of the sensors node sees it.
  /// \param usable False while nothing may use the perceptions (a required sensor has no
  /// recent data): a perception that says whether it is valid is left as not valid.
  virtual void set_perception(
    [[maybe_unused]] NavState & nav_state, [[maybe_unused]] bool usable = true)
  {
  }

  /// \brief Whether new data of this sensor makes the localizer and the controller run at
  /// once ("<sensor>.trigger", true by default). False for a sensor so fast that it would
  /// drag them to its rate, or whose data does not matter to them.
  [[nodiscard]] bool triggers() const {return triggers_;}

  /// \brief Returns the sensor name provided during \ref initialize.
  const std::string & get_sensor_name() const {return sensor_name_;}

  /// \brief The perception this handler keeps up to date, or nullptr: its own, not the value
  /// in the NavState. SensorsNode invalidates it once it is older than "forget_time"; the
  /// handler validates it again with new data.
  virtual std::shared_ptr<PerceptionBase> get_perception() const {return nullptr;}

protected:
  /// \brief The component of the sensors node.
  crom::Component & get_component() const {return *component_;}

  /// \brief Declares `key` of the NavState, of type `T`, written by this handler: in
  /// on_initialize(), every key it writes (NavState::declare()).
  template<typename T>
  void declare(const std::string & key)
  {
    get_configuring_state().template declare<T>(key);
  }

  /// \brief The NavState as the sensors node configures, for what declare() does not cover
  /// (NavState::allow_any_writer()). Only in on_initialize().
  /// \throws std::runtime_error Anywhere else.
  NavState & get_configuring_state() const
  {
    if (configuring_ == nullptr) {
      throw std::runtime_error(
              "the NavState is given to a perception handler only while it initializes: "
              "declare its keys in on_initialize()");
    }
    return *configuring_;
  }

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
  // While it initializes: see get_configuring_state().
  NavState * configuring_ {nullptr};
  bool triggers_ {true};

  /// \brief Name of the sensor (used as YAML parameter namespace prefix).
  std::string sensor_name_;
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__TYPES__PERCEPTIONS_HPP_
