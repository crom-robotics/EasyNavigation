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
/// \brief What one writer says on "diagnostics": its statuses by name, sent together.

#ifndef EASYNAV_COMMON__DIAGNOSTICS_HPP_
#define EASYNAV_COMMON__DIAGNOSTICS_HPP_

#include <chrono>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "crom/crom.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/diagnostic_msgs/msg/key_value.hpp"

#include "easynav_common/Time.hpp"

namespace easynav
{

/// @brief The topic every part of EasyNav says its diagnostics on (relative: in the namespace
/// of the component).
constexpr char kDiagnosticsTopic[] = "diagnostics";

/**
 * @class Diagnostics
 * @brief The diagnostics of one part of EasyNav (a node, a plugin): its statuses by name.
 *
 * "diagnostics" has many writers. Each one sends all its statuses in one message, so its
 * last message is everything it knows: when one changes, and all again every second, for
 * who arrives later (the TUI, the recovery system, rqt_robot_monitor).
 *
 * Used from one loop: report() and publish() in the same cycles. The texts it says keep their
 * room: once warm, repeating them allocates nothing.
 */
class Diagnostics
{
public:
  using Status = crom::diagnostic_msgs::msg::DiagnosticStatus;

  /// @param component Whose "diagnostics" it writes on.
  /// @param repeat How often everything is sent again when nothing changes.
  explicit Diagnostics(
    crom::Component & component,
    crom::Duration repeat = crom::Duration(std::chrono::seconds(1)))
  : out_(component.connect_out<crom::diagnostic_msgs::msg::DiagnosticArray>(kDiagnosticsTopic)),
    repeat_(repeat)
  {}

  /// @brief Says a status: it takes the place of the one with its name. Sent by publish().
  /// @return Whether it differs from what was said before under that name.
  bool report(const Status & status)
  {
    auto found = statuses_.find(status.name);
    if (found != statuses_.end() && same(found->second, status)) {
      return false;
    }
    statuses_[status.name] = status;
    changed_ = true;
    return true;
  }

  /// @brief A status made of its parts.
  bool report(
    const std::string & name, std::uint8_t level, const std::string & message,
    const std::string & hardware_id = "",
    const std::map<std::string, std::string> & values = {})
  {
    Status status;
    status.name = name;
    status.level = level;
    status.message = message;
    status.hardware_id = hardware_id;
    for (const auto & [key, value] : values) {
      crom::diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    }
    return report(status);
  }

  /// @brief Takes back a status: it is not said any more.
  /// @return Whether there was one with that name.
  bool remove(const std::string & name)
  {
    const bool removed = statuses_.erase(name) > 0;
    changed_ = changed_ || removed;
    return removed;
  }

  /// @brief What is said under a name now, if anything.
  [[nodiscard]] const Status * find(const std::string & name) const
  {
    const auto found = statuses_.find(name);
    return found == statuses_.end() ? nullptr : &found->second;
  }

  /// @brief How many statuses it says.
  [[nodiscard]] std::size_t size() const {return statuses_.size();}

  /// @brief Sends all the statuses if one changed since the last time, or if `repeat` went
  /// by. Nothing is sent before the first status.
  /// @param now The time of the cycle.
  /// @return Whether it sent.
  bool publish(crom::Time now)
  {
    if (statuses_.empty() && !changed_) {
      return false;
    }
    // Time went back (a simulation that starts again): what was timed is forgotten.
    const bool due = !sent_ || now < *sent_ || now - *sent_ >= repeat_;
    if (!changed_ && !due) {
      return false;
    }
    array_.header.stamp = to_stamp(now);
    array_.status.resize(statuses_.size());
    std::size_t i = 0;
    for (const auto & [name, status] : statuses_) {
      array_.status[i++] = status;
    }
    out_.set(array_);
    sent_ = now;
    changed_ = false;
    return true;
  }

private:
  static bool same(const Status & a, const Status & b)
  {
    if (a.level != b.level || a.message != b.message || a.hardware_id != b.hardware_id ||
      a.values.size() != b.values.size())
    {
      return false;
    }
    for (std::size_t i = 0; i < a.values.size(); ++i) {
      if (a.values[i].key != b.values[i].key || a.values[i].value != b.values[i].value) {
        return false;
      }
    }
    return true;
  }

  crom::Out<crom::diagnostic_msgs::msg::DiagnosticArray> out_;
  crom::Duration repeat_;
  // By name: sent in that order.
  std::map<std::string, Status> statuses_;
  // What it sends, kept from one time to the next.
  crom::diagnostic_msgs::msg::DiagnosticArray array_;
  std::optional<crom::Time> sent_;
  bool changed_ {false};
};

}  // namespace easynav

#endif  // EASYNAV_COMMON__DIAGNOSTICS_HPP_
