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
/// \brief Lifecycle-aware plugin loading and runtime switching shared by the EasyNav nodes.

#ifndef EASYNAV_CORE__PLUGINSWITCHER_HPP_
#define EASYNAV_CORE__PLUGINSWITCHER_HPP_

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "crom/crom.hpp"
#include "easynav_common/types/NavState.hpp"
#include "pluginlib/class_loader.hpp"

namespace easynav
{

/**
 * @class PluginSwitcher
 * @brief Owns the plugin instances of a node and reloads them on every configure.
 *
 * The component of the node has a "types parameter" (for instance "controller_types") with
 * the aliases of the plugins to load. Each alias X has a parameter "X.plugin" with the
 * pluginlib class name.
 *
 * Switching plugins is done with the life cycle of the component: deactivate, cleanup, set
 * the types parameter and configure again.
 *
 *  - \ref configure loads the plugins listed in the types parameter (call it from on_configure).
 *  - \ref release drops the instances. Call it from on_cleanup, on_shutdown, on_error and the
 *    destructor; it is idempotent. The plugin libraries are never unloaded (see
 *    keep_libraries_loaded()).
 *
 * The parameters of a plugin stay in the component after a release, with their last value:
 * the next instance that declares them gets that value.
 *
 * Instances are handed out as shared_ptr copies (\ref get, \ref get_all), so a cycle running
 * in another thread keeps its plugin alive even if it is released concurrently.
 *
 * @tparam PluginT Plugin base class (derived from MethodBase).
 */
template<typename PluginT>
class PluginSwitcher
{
public:
  /**
   * @param node Lifecycle node owning the plugins. Must outlive this object.
   * @param package Package that exports the plugin descriptions.
   * @param base_class Fully qualified plugin base class name.
   * @param types_parameter Name of the parameter listing the plugin aliases.
   * @param max_plugins Maximum number of simultaneous plugins (0 means unlimited).
   */
  PluginSwitcher(
    crom::Component & component,
    const std::string & package,
    const std::string & base_class,
    const std::string & types_parameter,
    size_t max_plugins = 1)
  : component_(component),
    loader_(std::make_unique<pluginlib::ClassLoader<PluginT>>(package, base_class)),
    base_class_(base_class),
    types_parameter_(types_parameter),
    max_plugins_(max_plugins)
  {
  }

  ~PluginSwitcher()
  {
    release();
    keep_libraries_loaded();
  }

  PluginSwitcher(const PluginSwitcher &) = delete;
  PluginSwitcher & operator=(const PluginSwitcher &) = delete;

  /// @brief What a node does with each plugin before the plugin initializes.
  using Prepare = std::function<void (PluginT &)>;

  /**
   * @brief Loads the plugins listed in the types parameter, declaring it if needed.
   * @param nav_state The navigation state as the node configures: each plugin declares the
   * keys it writes there.
   * @param prepare Called with each plugin before it is initialized: what the node gives it
   * that it may need while it initializes.
   * @return false (and nothing loaded) if the configuration is wrong or a plugin fails.
   */
  bool configure(NavState & nav_state, const Prepare & prepare = {})
  {
    const std::vector<std::string> types =
      component_.param(types_parameter_, std::vector<std::string>{}).get();

    if (max_plugins_ != 0 && types.size() > max_plugins_) {
      component_.error(
        "[%s] at most %zu plugin(s) can be instanced. [%zu] found",
        types_parameter_.c_str(), static_cast<size_t>(max_plugins_), types.size());
      return false;
    }

    std::vector<Loaded> loaded;
    for (const auto & type : types) {
      auto item = create(type, resolve_plugin_class(type), nav_state, prepare);
      if (!item) {
        discard(loaded);
        return false;
      }
      loaded.push_back(std::move(*item));
    }

    plugins_ = std::move(loaded);
    return true;
  }

  /**
   * @brief Drops every plugin instance (the libraries stay loaded). Idempotent.
   */
  void release()
  {
    std::vector<Loaded> old = std::move(plugins_);
    plugins_.clear();
    release_items(old);
  }

  /// @brief When the node is activated: the time inactive is not slowness of its plugins.
  void reset_rate_monitors()
  {
    for (const auto & item : plugins_) {
      item.instance->reset_rate_monitors();
    }
  }

  /// @brief First loaded plugin, or nullptr. Safe to call from any thread.
  std::shared_ptr<PluginT> get() const
  {
    return plugins_.empty() ? nullptr : plugins_.front().instance;
  }

  /// @brief Copy of the loaded plugins. Safe to call from any thread.
  std::vector<std::shared_ptr<PluginT>> get_all() const
  {
    std::vector<std::shared_ptr<PluginT>> ret;
    for (const auto & item : plugins_) {
      ret.push_back(item.instance);
    }
    return ret;
  }

  /**
   * @brief How often the plugins the types parameter lists work: the highest "<alias>.<which>"
   * of them ("freq" or "rt_freq", in Hz), or `fallback` if it lists none. Read from the
   * parameters, so it is known before the plugins are loaded: it is the rate of the stage
   * their node runs them in.
   */
  double frequency(const std::string & which, double fallback = 10.0) const
  {
    const std::vector<std::string> types =
      component_.param(types_parameter_, std::vector<std::string>{}).get();
    double highest = 0.0;
    for (const auto & alias : types) {
      highest = std::max(highest, component_.param(alias + "." + which, 10.0).get());
    }
    return highest > 0.0 ? highest : fallback;
  }

  /**
   * @brief The most often the plugins of this node run when something makes them run
   * besides their rate (new data of a sensor): the highest "<alias>.<which>" (Hz) of the
   * configured ones, 0 if none says (no limit but the loop that runs them). Read from the
   * parameters, as frequency().
   */
  double most(const std::string & which) const
  {
    const std::vector<std::string> types =
      component_.param(types_parameter_, std::vector<std::string>{}).get();
    double highest = 0.0;
    for (const auto & alias : types) {
      const double value = component_.param(alias + "." + which, 0.0).get();
      // A wrong value is given as it is: who asks tells it.
      if (!std::isfinite(value) || value < 0.0) {return value;}
      highest = std::max(highest, value);
    }
    return highest;
  }

  /// @brief Aliases of the plugins that are really loaded.
  std::vector<std::string> loaded_types() const
  {
    return aliases_of(plugins_);
  }

private:
  struct Loaded
  {
    std::string alias;
    std::string plugin_class;
    std::shared_ptr<PluginT> instance;
  };

  static std::vector<std::string> aliases_of(const std::vector<Loaded> & items)
  {
    std::vector<std::string> ret;
    for (const auto & item : items) {
      ret.push_back(item.alias);
    }
    return ret;
  }

  /// Class name of an alias: its "<alias>.plugin" parameter, or else the parameter overrides.
  // The class of a plugin: "<alias>.plugin".
  std::string resolve_plugin_class(const std::string & alias) const
  {
    return component_.param(alias + ".plugin", std::string()).get();
  }

  std::optional<Loaded> create(
    const std::string & alias, const std::string & plugin_class, NavState & nav_state,
    const Prepare & prepare)
  {
    try {
      component_.info(
        "Loading %s %s [%s]", base_class_.c_str(), alias.c_str(), plugin_class.c_str());

      Loaded item;
      item.alias = alias;
      item.plugin_class = plugin_class;
      item.instance = loader_->createSharedInstance(plugin_class);
      if (prepare) {prepare(*item.instance);}
      item.instance->initialize(component_, alias, nav_state);

      component_.info(
        "Loaded %s %s [%s]", base_class_.c_str(), alias.c_str(), plugin_class.c_str());
      return item;
    } catch (const std::exception & e) {
      component_.error(
        "Unable to load %s [%s] plugin [%s]. Error: %s", base_class_.c_str(), alias.c_str(),
        plugin_class.c_str(), e.what());
      return std::nullopt;
    }
  }

  void discard(std::vector<Loaded> & items)
  {
    release_items(items);
    items.clear();
  }

  /// Drops the instances. Their libraries stay loaded, see \ref keep_libraries_loaded.
  void release_items(std::vector<Loaded> & items)
  {
    for (auto & item : items) {
      item.instance.reset();
    }
  }

  /**
   * Hands the class loader over to a holder that is never destroyed, so the plugin libraries
   * are not unloaded while the nodes are created, released and destroyed.
   *
   * Plugins may leave code of their library in global state (e.g. std::function objects in a
   * process-wide registry); if that library is unloaded, calling it later calls code that is
   * gone. Loading a plugin right after unloading the library of another one also crashed
   * inside class_loader (seen with easynav_vff_controller after easynav_simple_controller).
   * Reloading the very same library usually hides the problem because it lands at the same
   * address. The libraries are still closed by class_loader when the process exits.
   */
  void keep_libraries_loaded()
  {
    static auto * const holder = new std::vector<std::shared_ptr<void>>();
    static std::mutex holder_mutex;

    std::lock_guard<std::mutex> lock(holder_mutex);
    holder->push_back(std::shared_ptr<void>(std::move(loader_)));
  }

  crom::Component & component_;

  // Declared before plugins_ so it is destroyed after them: the code of the instances
  // lives in the libraries this loader keeps open.
  std::unique_ptr<pluginlib::ClassLoader<PluginT>> loader_;
  const std::string base_class_;
  const std::string types_parameter_;
  const size_t max_plugins_;

  // Loaded in configure and released in cleanup, when no step of any loop runs (CROM D-87):
  // read by the steps without a lock.
  std::vector<Loaded> plugins_;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__PLUGINSWITCHER_HPP_
