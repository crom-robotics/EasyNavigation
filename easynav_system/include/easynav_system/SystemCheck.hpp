// Copyright 2026 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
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
/// \brief Whether this EasyNav fits in the system of its robot, before the robot moves.

#ifndef EASYNAV_SYSTEM__SYSTEMCHECK_HPP_
#define EASYNAV_SYSTEM__SYSTEMCHECK_HPP_

#include <chrono>
#include <functional>
#include <string>
#include <vector>

namespace easynav
{

/// @brief What a check of the system says.
struct SystemCheckResult
{
  bool ok {false};
  std::string report;  ///< What it found; what went wrong if it could not be made.
};

/// @brief Checks this EasyNav, called `process` in the system file `file`.
using SystemCheck =
  std::function<SystemCheckResult(const std::string & file, const std::string & process)>;

/// @brief Whether this process runs only to say what it declares (CROM_DESCRIBE).
bool is_describing_itself();

/// @brief The programs a check runs: other ones only in tests.
struct SystemCheckPrograms
{
  std::vector<std::string> itself;     ///< Empty: this process, with its own arguments.
  std::string crom {"crom"};           ///< Looked for in PATH.
  std::chrono::milliseconds timeout {30000};  ///< The most each of them takes.
};

/// @brief Runs `crom check` with what this very process declares.
///
/// It is started again with the same arguments, only to describe itself (in a domain of its
/// own: nothing runs and nothing is published), and `crom check` says whether that fits with
/// the rest of the system file: topics, types, freshness, real time, memory. Takes a second
/// or two. Not in a step.
SystemCheckResult check_this_process(
  const std::string & file, const std::string & process,
  const SystemCheckPrograms & programs = {});

}  // namespace easynav

#endif  // EASYNAV_SYSTEM__SYSTEMCHECK_HPP_
