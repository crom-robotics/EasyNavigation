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
/// \brief The life cycle of the nodes of EasyNav: CROM components in one group.
///
/// The system node leads the group and the other nodes follow it, each with its code for
/// the transitions (its on_transition()). CROM runs that code in order, all or none going
/// up, and never while a step of the group runs.

#ifndef EASYNAV_CORE__TRANSITIONS_HPP_
#define EASYNAV_CORE__TRANSITIONS_HPP_

#include <optional>
#include <string>
#include <vector>

#include "crom/crom.hpp"

namespace easynav
{

/// @brief Arguments of a node: its remappings and parameters, or those of the process.
using NodeArguments = std::optional<std::vector<std::string>>;

/// @brief A CROM component with the arguments of a node.
inline crom::Component make_component(const std::string & name, const NodeArguments & arguments)
{
  return arguments ? crom::Component(name, "/", *arguments) : crom::Component(name);
}

/// @brief Configures with `configure`; whatever it set up is released with `cleanup` if it
/// refuses or throws, so a node is never left half configured. The exception goes on.
template<typename Configure, typename Cleanup>
bool configure_or_undo(Configure && configure, Cleanup && cleanup)
{
  bool configured = false;
  try {
    configured = configure();
  } catch (...) {
    cleanup();
    throw;
  }
  if (!configured) {
    cleanup();
  }
  return configured;
}

/// @brief Makes a transition of a node by hand, with its own code for it (and that of the
/// nodes that follow it): for programs and tests with no cycle of the node running.
template<typename Node>
bool make_transition(Node & node, crom::Transition transition)
{
  return node.transition(transition, [&node](crom::Transition t) {return node.on_transition(t);});
}

}  // namespace easynav

#endif  // EASYNAV_CORE__TRANSITIONS_HPP_
