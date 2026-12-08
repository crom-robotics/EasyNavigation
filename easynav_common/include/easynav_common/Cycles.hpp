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

#ifndef EASYNAV_COMMON__CYCLES_HPP_
#define EASYNAV_COMMON__CYCLES_HPP_

namespace easynav
{

/// @brief The name of the real-time cycles of the components of EasyNav.
///
/// A node that works in the real-time loop has, besides its main cycles, cycles with this
/// name: they are what the real-time sequence of the system runs (`/localizer_node:rt` in
/// `crom ps`), and what keeps the transforms asked with `component.tf(kRealTimeCycle)`.
inline constexpr char kRealTimeCycle[] = "rt";

}  // namespace easynav

#endif  // EASYNAV_COMMON__CYCLES_HPP_
