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

#include <stdexcept>

#include "crom/crom.hpp"

namespace easynav
{

/// @brief The name of the real-time cycles of the components of EasyNav.
///
/// A node that works in the real-time loop has, besides its main cycles, cycles with this
/// name: they are what the real-time sequence of the system runs (`/localizer_node:rt` in
/// `crom ps`), and what keeps the transforms asked with `component.tf(kRealTimeCycle)`.
inline constexpr char kRealTimeCycle[] = "rt";

namespace detail
{
// The cycle of CROM the step running in this thread belongs to.
inline thread_local crom::Cycle * cycle_in_progress = nullptr;
}  // namespace detail

/// @brief The cycle of CROM the step in progress in this thread runs in: its time
/// (`now()`), whether time started again (`time_reset()`), its spans for `crom trace`.
///
/// What an update of a plugin, a perception handler or a part of the recovery system asks
/// instead of the time of a node: the time of the cycle is the time of the whole update.
/// @throws std::logic_error Outside a step.
inline crom::Cycle & current_cycle()
{
  if (detail::cycle_in_progress == nullptr) {
    throw std::logic_error("current_cycle() is only for the step of a cycle");
  }
  return *detail::cycle_in_progress;
}

/// @brief Whether a step is in progress in this thread.
inline bool in_cycle() {return detail::cycle_in_progress != nullptr;}

/// @brief Makes `cycle` the cycle in progress of this thread while it lives: what a node
/// does around the step it runs. Steps inside steps keep the outer one when they end.
class CycleInProgress
{
public:
  explicit CycleInProgress(crom::Cycle & cycle)
  : before_(detail::cycle_in_progress)
  {
    detail::cycle_in_progress = &cycle;
  }
  ~CycleInProgress() {detail::cycle_in_progress = before_;}
  CycleInProgress(const CycleInProgress &) = delete;
  CycleInProgress & operator=(const CycleInProgress &) = delete;

private:
  crom::Cycle * before_;
};

}  // namespace easynav

#endif  // EASYNAV_COMMON__CYCLES_HPP_
