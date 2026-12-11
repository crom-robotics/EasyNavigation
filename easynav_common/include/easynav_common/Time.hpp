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

#include "crom/builtin_interfaces/msg/time.hpp"
#include "crom/crom.hpp"

namespace easynav
{

/// Time in EasyNav is the time of the domain, as CROM gives it (D-92): an instant is a
/// crom::Time (inside a step, crom::Cycle::now(), the same for the whole step) and a span a
/// crom::Duration. These are the conversions to the stamps of messages, by CROM's rules.

/// @brief The instant of the stamp of a message.
inline crom::Time to_time(const crom::builtin_interfaces::msg::Time & stamp)
{
  return crom::Time::from_msg(stamp);
}

/// @brief The stamp of a message for an instant.
inline crom::builtin_interfaces::msg::Time to_stamp(crom::Time t)
{
  return t.to_msg<crom::builtin_interfaces::msg::Time>();
}

}  // namespace easynav

#endif  // EASYNAV_COMMON__TIME_HPP_
