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

#ifndef EASYNAV_COMMON__INTERNALTOPICS_HPP_
#define EASYNAV_COMMON__INTERNALTOPICS_HPP_

#include "crom/crom.hpp"

namespace easynav
{

/// @brief The options of an input of what EasyNav itself makes: the robot pose, the plan, the
/// navigation state, the commands of its recovery system, its perceptions.
///
/// Local: only the components of this machine feed it, never a ROS 2 node, a recording or
/// another machine, so that nothing from the network can move the robot. What EasyNav
/// writes on those topics is still seen outside (RViz, `ros2 topic echo`).
inline crom::Options internal_input()
{
  crom::Options options;
  options.local = true;
  return options;
}

}  // namespace easynav

#endif  // EASYNAV_COMMON__INTERNALTOPICS_HPP_
