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
#include <optional>
#include <string>
#include <vector>

#include "crom/crom.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_common/types/RobotGeometry.hpp"
#include "easynav_core/RateMonitor.hpp"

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
 * when it runs. Its update is given the navigation state, as always; the cycle it runs in is
 * cycle(): the time of that cycle is the time of the whole update.
 *
 * Whether it keeps each rate is told in the diagnostics "<plugin>.rt_rate" and
 * "<plugin>.rate": a WARN when not (see RateMonitor), never more.
 */
class MethodBase
{
public:
  MethodBase() = default;
  virtual ~MethodBase() = default;

  /**
   * @brief Initializes the plugin: called by the node that loads it, when it configures.
   *
   * Reads its rates, declares the keys of its diagnostics of them and calls on_initialize().
   *
   * @param component The component of the node. It outlives the plugin.
   * @param plugin_name Name of the plugin (used for parameters and messages).
   * @param nav_state The navigation state as the node configures: where the plugin declares
   * the keys it writes (declare()).
   * @throws std::runtime_error on initialization failure.
   */
  void initialize(
    crom::Component & component, const std::string & plugin_name,
    NavState & nav_state);

  /**
   * @brief Hook for the setup of derived classes: parameters, inputs, outputs, and the keys
   * of the navigation state it writes (declare()).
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

  /// @brief The cycle of CROM the update in progress runs in: `cycle().now()` is the time
  /// of the whole update. Only inside update() and update_rt().
  [[nodiscard]] static crom::Cycle & cycle() {return current_cycle();}

  /// @brief The transforms as the cycles that are not real-time see them. For update().
  [[nodiscard]] crom::Tf & get_tf();

  /// @brief The transforms as the real-time cycles see them. For update_rt(). Making them
  /// allocates memory: a plugin that uses them asks for them in on_initialize() too.
  [[nodiscard]] crom::Tf & get_rt_tf();

  /// @brief How often the real-time update runs: "<plugin>.rt_freq" (Hz).
  [[nodiscard]] double get_rt_frequency() const {return rt_frequency_;}

  /// @brief How often the update that is not real-time runs: "<plugin>.freq" (Hz).
  [[nodiscard]] double get_frequency() const {return frequency_;}

  /// @brief Forgets the rates measured: the time a plugin was not asked to run (EasyNav was
  /// inactive) is not slowness. Its node calls it.
  void reset_rate_monitors();

  /// @brief The rate the real-time update really keeps.
  [[nodiscard]] const RateMonitor & get_rt_rate_monitor() const {return rt_rate_.monitor;}

  /// @brief The rate the update that is not real-time really keeps.
  [[nodiscard]] const RateMonitor & get_rate_monitor() const {return rate_.monitor;}

  /// @brief The updates of a plugin whose rate its base counts and tells.
  struct CountedRates
  {
    bool real_time {false};      ///< "diagnostics.<plugin>.rt_rate"
    bool not_real_time {false};  ///< "diagnostics.<plugin>.rate"
  };

protected:
  /// @brief The rates its base counts (count_rt_run(), count_run()): only those have their
  /// diagnostic declared. None by default.
  [[nodiscard]] virtual CountedRates counted_rates() const {return {};}

  /// @brief Declares `key` of the navigation state, of type `T`, written by this plugin: in
  /// on_initialize(), every key it writes (NavState::declare()).
  template<typename T>
  void declare(const std::string & key)
  {
    get_configuring_state().template declare<T>(key);
  }

  /// @brief Declares the diagnostic `key` (a DiagnosticStatus) and makes it a member of the
  /// group "diagnostics": in on_initialize().
  void declare_diagnostic(const std::string & key);

  /// @brief The navigation state as the node configures, for what declare() does not cover
  /// (NavState::allow_any_writer(), NavState::can_set()). Only in on_initialize().
  /// @throws std::runtime_error Anywhere else.
  [[nodiscard]] NavState & get_configuring_state() const;

  /**
   * @brief Counts a run of the real-time update, at \p now, and tells whether it keeps
   * "<plugin>.rt_freq": in "diagnostics.<plugin>.rt_rate", the first time and when it changes.
   *
   * Two nodes may have plugins of the same name, and a key has one writer: the second one
   * tells it in "diagnostics.<node>.<plugin>.rt_rate".
   */
  void count_rt_run(crom::Time now, NavState & nav_state) {count(rt_rate_, now, nav_state);}

  /// @brief The same for the other update: "<plugin>.freq", in "diagnostics.<plugin>.rate".
  void count_run(crom::Time now, NavState & nav_state) {count(rate_, now, nav_state);}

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
  // The rate of one of its updates, and what was last told of it.
  struct Rate
  {
    RateMonitor monitor;
    const char * parameter;  // "rt_freq" or "freq"
    const char * name;  // "rt_rate" or "rate"
    std::optional<RateMonitor::Status> told;
    std::string key;
    crom::diagnostic_msgs::msg::DiagnosticStatus diagnostic;
  };
  void count(Rate & rate, crom::Time now, NavState & nav_state);
  // What a base class of plugins makes for all of them before on_initialize(): the keys it
  // writes, the names it traces with.
  virtual void initialize_base([[maybe_unused]] NavState & nav_state) {}
  // Its diagnostic key, declared: "diagnostics.<plugin>.<name>", or with the node in front if
  // another plugin of that name writes that one.
  void declare_rate(Rate & rate, NavState & nav_state);

  crom::Component * component_ {nullptr};
  // While it initializes: see get_configuring_state().
  NavState * configuring_ {nullptr};
  // Made the first time each is asked for, by the thread that uses it.
  std::optional<crom::Tf> tf_;
  std::optional<crom::Tf> rt_tf_;
  std::string plugin_name_;
  // Made at initialize(): the spans of the cycles copy nothing.
  std::optional<crom::SpanName> update_span_;
  std::optional<crom::SpanName> update_rt_span_;
  double rt_frequency_ {10.0};
  double frequency_ {10.0};
  Rate rt_rate_ {{}, "rt_freq", "rt_rate", {}, {}, {}};
  Rate rate_ {{}, "freq", "rate", {}, {}, {}};
};

}  // namespace easynav

#endif  // EASYNAV_CORE__METHODBASE_HPP_
