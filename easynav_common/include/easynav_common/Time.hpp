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

#ifndef EASYNAV_COMMON__TIME_HPP_
#define EASYNAV_COMMON__TIME_HPP_

#include <cmath>
#include <cstdint>

#include "builtin_interfaces/msg/time.hpp"

namespace easynav
{

/// Time in EasyNav is the time of the domain, as CROM gives it: nanoseconds since the Unix
/// epoch in a std::int64_t. Inside a step it is crom::Cycle::now_ns(), the same for the
/// whole step. These are the conversions to what messages and people use.

constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;

/// @brief The instant of the stamp of a message.
inline std::int64_t to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond + stamp.nanosec;
}

/// @brief The stamp of a message for an instant.
inline builtin_interfaces::msg::Time to_stamp(std::int64_t ns)
{
  // Floor division: the nanoseconds of a stamp are never negative
  std::int64_t seconds = ns / kNanosecondsPerSecond;
  std::int64_t rest = ns % kNanosecondsPerSecond;
  if (rest < 0) {
    rest += kNanosecondsPerSecond;
    seconds -= 1;
  }
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(seconds);
  stamp.nanosec = static_cast<std::uint32_t>(rest);
  return stamp;
}

/// @brief An instant or a span, in seconds.
constexpr double to_seconds(std::int64_t ns) {return static_cast<double>(ns) * 1e-9;}

/// @brief A span in seconds, in nanoseconds.
inline std::int64_t from_seconds(double seconds)
{
  return static_cast<std::int64_t>(std::llround(seconds * 1e9));
}

}  // namespace easynav

#endif  // EASYNAV_COMMON__TIME_HPP_
