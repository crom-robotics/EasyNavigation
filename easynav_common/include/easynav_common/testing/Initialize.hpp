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
/// \brief For the tests of a plugin or a perception handler alone, without a node.

#ifndef EASYNAV_COMMON__TESTING__INITIALIZE_HPP_
#define EASYNAV_COMMON__TESTING__INITIALIZE_HPP_

#include <string>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"

namespace easynav
{
namespace testing
{

/// @brief Initializes `plugin` (a plugin or a perception handler) in `component` as its node
/// does, with a navigation state of its own to declare its keys in: for a test whose plugin
/// writes in no state the test reads, or in one where its keys are made by its first value.
template<typename Plugin>
void initialize(Plugin & plugin, crom::Component & component, const std::string & name)
{
  NavState own;
  plugin.initialize(component, name, own);
}

}  // namespace testing
}  // namespace easynav

#endif  // EASYNAV_COMMON__TESTING__INITIALIZE_HPP_
