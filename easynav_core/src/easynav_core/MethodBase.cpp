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
#include <stdexcept>
#include <string>

#include "easynav_common/Cycles.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

void
MethodBase::initialize(crom::Component & component, const std::string & plugin_name)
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

  on_initialize();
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

TextView
MethodBase::text_view(const std::string & name) const
{
  return TextView(get_component(), topic(name));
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
