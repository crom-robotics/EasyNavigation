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
/// \brief Declaration of the base class MethodBase used in plugin-based EasyNav method components.

#ifndef EASYNAV_CORE__METHODBASE_HPP_
#define EASYNAV_CORE__METHODBASE_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "crom/crom.hpp"

#include "easynav_common/TextView.hpp"
#include "easynav_common/types/RobotGeometry.hpp"

namespace easynav
{

/**
 * @class MethodBase
 * @brief Base class for Easy Navigation method plugins: localizers, controllers, planners,
 * maps managers, recovery managers.
 *
 * A plugin works with the CROM component of the node that loads it: there it declares its
 * parameters ("<plugin>.<name>"), opens its inputs and outputs, and says things for people.
 *
 * Each plugin says how often it works: "<plugin>.rt_freq" for its real-time update and
 * "<plugin>.freq" for the other (Hz). Those are the rates of the stages its node runs it in:
 * CROM keeps them without drift and counts every cycle, held, late or skipped (`crom ps`
 * shows each plugin with its rate; `crom trace` when each one ran). A plugin does not decide
 * when it runs, and its update is given the cycle it runs in: the time of that cycle is the
 * time of the whole update.
 */
class MethodBase
{
public:
  MethodBase() = default;
  virtual ~MethodBase() = default;

  /**
   * @brief Initializes the plugin: called by the node that loads it.
   *
   * Reads its rates and calls on_initialize().
   *
   * @param component The component of the node. It outlives the plugin.
   * @param plugin_name Name of the plugin (used for parameters and messages).
   * @throws std::runtime_error on initialization failure.
   */
  virtual void initialize(crom::Component & component, const std::string & plugin_name);

  /**
   * @brief Hook for the setup of derived classes: parameters, inputs, outputs.
   * @throws std::runtime_error on initialization failure.
   */
  virtual void on_initialize() {}

  /// @brief The component of the node that loaded this plugin.
  [[nodiscard]] crom::Component & get_component() const;

  /// @brief The name assigned to the plugin.
  [[nodiscard]] const std::string & get_plugin_name() const;

  /**
   * @brief The robot's geometry ("system_node.robot_geometry.*").
   * @param legacy This plugin's deprecated parameters for each field, relative to its name
   * (e.g. "robot_radius" for "<plugin_name>.robot_radius"): applied, with a warning, unless
   * "robot_geometry" configures that field.
   */
  [[nodiscard]] RobotGeometry get_robot_geometry(const LegacyRobotGeometryNames & legacy = {});

  /// @brief The name of a topic of this plugin: "<node>/<plugin>/<name>".
  [[nodiscard]] std::string topic(const std::string & name) const;

  /**
   * @brief A line of this plugin for people, on "<node>/<plugin>/<name>/stringview": what a
   * printer of the NavState was. The TUI and `ros2 easynav nav_state` show it with the rest.
   *
   * Kept by the plugin and shown from its update that is not real-time
   * (`view.show([&](bool) {...})`): the text is only made while somebody reads it.
   */
  [[nodiscard]] TextView text_view(const std::string & name) const;

  /// @brief The transforms as the cycles that are not real-time see them. For update().
  [[nodiscard]] crom::Tf & get_tf();

  /// @brief The transforms as the real-time cycles see them. For update_rt().
  [[nodiscard]] crom::Tf & get_rt_tf();

  /// @brief How often the real-time update runs: "<plugin>.rt_freq" (Hz).
  [[nodiscard]] double get_rt_frequency() const {return rt_frequency_;}

  /// @brief How often the update that is not real-time runs: "<plugin>.freq" (Hz).
  [[nodiscard]] double get_frequency() const {return frequency_;}

protected:
  /// @brief The names its updates are traced with ("<plugin>.update", "<plugin>.update_rt"):
  /// `crom trace` shows each update of the plugin within the step of its node.
  /// They throw if the plugin was not initialized.
  [[nodiscard]] const crom::SpanName & update_span() const;
  [[nodiscard]] const crom::SpanName & update_rt_span() const;

  /**
   * @brief The value of a parameter of this plugin: "<plugin>.<name>", the one given from
   * outside or the default. A double, an int, a bool, text, or a vector of them.
   */
  template<typename T>
  T parameter(const std::string & name, const T & default_value)
  {
    return get_component().param(plugin_name_ + "." + name, default_value).get();
  }

  std::int64_t parameter(const std::string & name, int default_value)
  {
    return parameter<std::int64_t>(name, default_value);
  }

  std::string parameter(const std::string & name, const char * default_value)
  {
    return parameter<std::string>(name, default_value);
  }

private:
  crom::Component * component_ {nullptr};
  // Made the first time each is asked for, by the thread that uses it.
  std::optional<crom::Tf> tf_;
  std::optional<crom::Tf> rt_tf_;
  std::string plugin_name_;
  // Made at initialize(): the spans of the cycles copy nothing.
  std::optional<crom::SpanName> update_span_;
  std::optional<crom::SpanName> update_rt_span_;
  double rt_frequency_ {10.0};
  double frequency_ {10.0};
};

}  // namespace easynav

#endif  // EASYNAV_CORE__METHODBASE_HPP_
