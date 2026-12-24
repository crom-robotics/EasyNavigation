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
/// \brief Every device that speaks on the safety channel, and what they impose together.

#ifndef EASYNAV_SYSTEM__SAFETY__SAFETYDEVICES_HPP_
#define EASYNAV_SYSTEM__SAFETY__SAFETYDEVICES_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "crom/crom.hpp"

#include "easynav_system/safety/SafetyChannelMonitor.hpp"

namespace easynav::safety
{

/**
 * @class SafetyDevices
 * @brief The devices of the safety channel (a PLC, a scanner...), each with its own status:
 * the most restrictive wins.
 *
 * One stop stops the robot, whatever the others say; the lowest of the speed limits applies;
 * and a device that was heard once and is silent, or says something invalid, is a stop until
 * it speaks well again (or EasyNav is configured again): nobody speaks for another.
 *
 * A device is told from the others by the "header.frame_id" of its status; one that gives none,
 * by its publisher. A publisher with no name that appears while another with no name is silent
 * takes its place: it is the same device, started again.
 *
 * Used from one chain, the real-time one: it never waits, and allocates nothing once warm.
 */
class SafetyDevices
{
public:
  using Status = SafetyChannelMonitor::Status;
  using Condition = SafetyChannelMonitor::Condition;

  /// @brief At most this many devices: one more is a stop.
  static constexpr std::size_t kMost = 8;

  struct Evaluation
  {
    SafetyChannelState state;
    Condition condition {Condition::NO_STATUS};
    int device {-1};  ///< Whose restriction it is; nobody's: the first; -1: none known.
    bool operator==(const Evaluation & other) const
    {
      return state == other.state && condition == other.condition && device == other.device;
    }
  };

  /// @brief Sets the \p timeout (s, > 0) of every device and forgets them all.
  void configure(double timeout);

  /// @brief At \p now, a new status \p msg of publisher \p writer is found, published at \p sent.
  void received(const Status & msg, std::uint64_t writer, crom::Time sent, crom::Time now);

  /// @brief What came last is not good any more, whatever its age.
  void expired();

  /// @brief Something that is no status was received, and \p why: a stop until the next status.
  void unreadable(const char * why);

  /// @brief What they impose together at \p now.
  Evaluation evaluate(crom::Time now);

  /// @brief The name of a device of an Evaluation, or "".
  [[nodiscard]] const char * name(int device) const;

  /// @brief The last status of a device of an Evaluation, if it is known.
  [[nodiscard]] const Status * last_status(int device) const;

  /// @brief Why what a device of an Evaluation said is invalid, or "".
  [[nodiscard]] const char * invalid_reason(int device) const;

private:
  struct Device
  {
    std::string name;
    std::uint64_t writer {0};
    SafetyChannelMonitor monitor;
  };

  // The device that says \p msg: known, taking the place of one, or new; null: too many.
  Device * device_of(const Status & msg, std::uint64_t writer, crom::Time now);
  [[nodiscard]] const Device * at(int device) const;

  double timeout_ {0.0};
  std::vector<Device> devices_;
  std::size_t last_ {0};  // Who spoke last.
  bool too_many_ {false};
  SafetyChannelMonitor unread_;  // Holds why, while the last message could not be read.
  bool unreadable_ {false};
};

}  // namespace easynav::safety

#endif  // EASYNAV_SYSTEM__SAFETY__SAFETYDEVICES_HPP_
