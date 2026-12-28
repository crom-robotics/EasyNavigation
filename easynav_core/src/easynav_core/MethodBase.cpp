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

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "easynav_common/Cycles.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

namespace
{
// The room of the text of a diagnostic of a rate.
constexpr std::size_t kRateText = 160;
}  // namespace

void
MethodBase::initialize(
  crom::Component & component, const std::string & plugin_name, NavState & nav_state)
{
  component_ = &component;
  plugin_name_ = plugin_name;
  update_span_.emplace(plugin_name + ".update");
  update_rt_span_.emplace(plugin_name + ".update_rt");
  tf_.reset();
  rt_tf_.reset();

  for (auto [name, frequency] : {std::pair{"rt_freq", &rt_frequency_}, {"freq", &frequency_}}) {
    *frequency = parameter(name, 10.0);
    // Not just <= 0: NaN and infinity are no rates either.
    if (!std::isfinite(*frequency) || *frequency <= 0.0) {
      throw std::runtime_error(
              "[" + plugin_name + "] Invalid frequency configuration: " + plugin_name + "." +
              name + "=" + std::to_string(*frequency) + " (must be finite and > 0.0)");
    }
  }

  rt_rate_.monitor.configure(rt_frequency_);
  rate_.monitor.configure(frequency_);
  rt_rate_.told.reset();
  rate_.told.reset();
  // Only the rates its base counts: a key for an update it has not would take the name of the
  // one of another plugin of the same name that has it.
  const CountedRates counted = counted_rates();
  rt_rate_.key.clear();
  rate_.key.clear();
  if (counted.real_time) {declare_rate(rt_rate_, nav_state);}
  if (counted.not_real_time) {declare_rate(rate_, nav_state);}
  initialize_base(nav_state);

  // Only while it initializes, even if it throws.
  configuring_ = &nav_state;
  struct Done
  {
    NavState * & configuring;
    ~Done() {configuring = nullptr;}
  } done {configuring_};
  on_initialize();
}

void
MethodBase::declare_rate(Rate & rate, NavState & nav_state)
{
  rate.diagnostic = {};
  rate.diagnostic.name = plugin_name_ + "." + rate.name;
  if (!nav_state.can_set("diagnostics." + rate.diagnostic.name)) {
    rate.diagnostic.name = get_component().name() + "." + rate.diagnostic.name;
  }
  rate.key = "diagnostics." + rate.diagnostic.name;
  rate.diagnostic.hardware_id = get_component().name();
  // Room for any text count() says: saying another allocates nothing.
  rate.diagnostic.message.reserve(kRateText);
  nav_state.declare<crom::diagnostic_msgs::msg::DiagnosticStatus>(rate.key);
  nav_state.add_to_group("diagnostics", rate.key);
}

void
MethodBase::declare_diagnostic(const std::string & key)
{
  NavState & nav_state = get_configuring_state();
  nav_state.declare<crom::diagnostic_msgs::msg::DiagnosticStatus>(key);
  nav_state.add_to_group("diagnostics", key);
}

NavState &
MethodBase::get_configuring_state() const
{
  if (configuring_ == nullptr) {
    throw std::runtime_error(
            "the navigation state is given to a plugin only while it initializes: declare its "
            "keys in on_initialize()");
  }
  return *configuring_;
}

void
MethodBase::reset_rate_monitors()
{
  rt_rate_.monitor.reset();
  rate_.monitor.reset();
}

void
MethodBase::count(Rate & rate, crom::Time now, NavState & nav_state)
{
  using Status = crom::diagnostic_msgs::msg::DiagnosticStatus;
  if (rate.key.empty()) {
    throw std::logic_error(
            "[" + plugin_name_ + "] counts its " + rate.name + ", which its base does not declare "
            "(counted_rates())");
  }
  const auto & monitor = rate.monitor;
  const auto status = rate.monitor.update(now.seconds());
  rate.monitor.run(now.seconds());
  if (rate.told == status) {
    return;  // Nothing new: neither written nor allocated.
  }
  // The first one too: it takes the place of what another plugin of this name left.
  rate.told = status;

  char text[kRateText];
  int size = std::snprintf(text, sizeof(text), "%s %.1f Hz", rate.parameter, monitor.frequency());
  const auto add = [&](const char * format, auto ... values) {
      std::snprintf(text + size, sizeof(text) - size, format, values ...);
    };
  // Only told, nothing to mitigate: never an ERROR for the recovery system.
  rate.diagnostic.level = status == RateMonitor::Status::OK ? Status::OK : Status::WARN;
  if (status == RateMonitor::Status::ERROR) {
    add(" not kept for %.0f s: %.1f Hz", monitor.slow_windows() * monitor.window(), monitor.rate());
  } else if (status == RateMonitor::Status::WARN) {
    add(" not kept: %.1f Hz", monitor.rate());
  } else {
    add("%s", monitor.rate() > 0.0 ? " kept" : ": measuring");
  }
  rate.diagnostic.message = text;
  if (status != RateMonitor::Status::OK) {
    get_component().warn("[%s] %s", plugin_name_.c_str(), text);
  } else if (monitor.rate() > 0.0) {
    get_component().info("[%s] %s", plugin_name_.c_str(), text);
  }
  nav_state.set(rate.key, rate.diagnostic);
}

const crom::SpanName &
MethodBase::update_span() const
{
  if (!update_span_) {
    throw std::runtime_error("the plugin was not initialized: it has no component yet");
  }
  return *update_span_;
}

const crom::SpanName &
MethodBase::update_rt_span() const
{
  if (!update_rt_span_) {
    throw std::runtime_error("the plugin was not initialized: it has no component yet");
  }
  return *update_rt_span_;
}

crom::Component &
MethodBase::get_component() const
{
  if (component_ == nullptr) {
    throw std::runtime_error("the plugin was not initialized: it has no component yet");
  }
  return *component_;
}

std::string
MethodBase::topic(const std::string & name) const
{
  return get_component().name() + "/" + plugin_name_ + "/" + name;
}

crom::Tf &
MethodBase::get_tf()
{
  if (!tf_) {tf_.emplace(get_component().tf());}
  return *tf_;
}

crom::Tf &
MethodBase::get_rt_tf()
{
  if (!rt_tf_) {rt_tf_.emplace(get_component().tf(kRealTimeCycle));}
  return *rt_tf_;
}

const std::string &
MethodBase::get_plugin_name() const
{
  return plugin_name_;
}

RobotGeometry
MethodBase::get_robot_geometry(const LegacyRobotGeometryNames & legacy)
{
  auto full = [this](const std::string & name) {
      return name.empty() ? name : plugin_name_ + "." + name;
    };
  return easynav::get_robot_geometry(
    get_component(), {full(legacy.radius), full(legacy.inscribed_radius), full(legacy.height)});
}

}  // namespace easynav
