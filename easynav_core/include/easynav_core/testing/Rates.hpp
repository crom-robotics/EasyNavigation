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
/// \brief For the tests of what a node leaves in the navigation state.

#ifndef EASYNAV_CORE__TESTING__RATES_HPP_
#define EASYNAV_CORE__TESTING__RATES_HPP_

#include <cstddef>
#include <string>
#include <vector>

namespace easynav
{
namespace testing
{

/// @brief The dump (NavState::debug_string()) of a navigation state that only has the rates of
/// these plugins ("my_map"), in this order: both of each declared in the group "diagnostics",
/// after `before` (what their node declares there first), and that of the update that is not
/// real-time ("my_map.rate") said. The plugins left nothing else.
inline std::string dump_of_rates(
  const std::vector<std::string> & plugins, const std::vector<std::string> & before = {})
{
  std::string group;
  std::string values;
  std::size_t members = 0;
  const auto add = [&](const std::string & key) {
      group += (group.empty() ? "" : ", ") + key;
      ++members;
    };
  for (const auto & key : before) {
    add(key);
  }
  for (const auto & plugin : plugins) {
    add("diagnostics." + plugin + ".rt_rate");
    add("diagnostics." + plugin + ".rate");
    values += "diagnostics." + plugin + ".rate = <crom::diagnostic_msgs::msg::DiagnosticStatus>\n";
  }
  return "diagnostics = " + std::to_string(members) + " [" + group + "]\n" + values;
}

}  // namespace testing
}  // namespace easynav

#endif  // EASYNAV_CORE__TESTING__RATES_HPP_
