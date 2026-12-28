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

#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "easynav_system/SystemCheck.hpp"
#include "easynav_system/SystemNode.hpp"

/// EasyNav: `system_main --ros-args --params-file <parameters>`.
///
/// One process with the seven components of EasyNav, its chains and its activities. It runs
/// until it is told to stop (Ctrl+C, a shutdown of the life cycle of /system_node) or until it
/// cannot go on, and leaves the robot stopped. `crom ps` shows every step with its rate while
/// it runs.
int main(int argc, char ** argv)
{
  try {
    // Its remappings and parameters: those of its command line.
    easynav::SystemNode system(std::vector<std::string>(argv, argv + argc));
    // Made in safety mode only, before the robot may move.
    system.set_system_check(
      [](const std::string & file, const std::string & process) {
        return easynav::check_this_process(file, process);
      });
    const auto result = system.run();
    if (!result.ok) {
      // Last thing on the terminal, after what every component said.
      std::fprintf(
        stderr,
        "\n========================== EasyNav terminated ===========================\n"
        "%s\n"
        "=========================================================================\n",
        result.reason.c_str());
      return 1;
    }
    return 0;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "EasyNav could not start: %s\n", e.what());
    return 1;
  }
}
