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
/// \brief Declaration of the SafetyChannelMonitor class.

#ifndef EASYNAV_SYSTEM__SAFETY__SAFETYCHANNELMONITOR_HPP_
#define EASYNAV_SYSTEM__SAFETY__SAFETYCHANNELMONITOR_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/easynav_interfaces/msg/safety_status.hpp"

#include "easynav_core/SafetyChannel.hpp"

namespace easynav::safety
{

/**
 * @class SafetyChannelMonitor
 * @brief Turns the safety channel's SafetyStatus messages into what EasyNav applies.
 *
 * With no valid status within the last timeout, the status is lost, and that is treated as a
 * protective stop. Times are those of CROM, on the clock of the domain: when a status was
 * published, corrected by CROM if who publishes it has a clock of its own. The stamp in the
 * header of the status is not looked at.
 *
 * Used from one chain, the real-time one: it never waits, and allocates nothing once warm.
 */
class SafetyChannelMonitor
{
public:
  using Status = crom::easynav_interfaces::msg::SafetyStatus;

  /// @brief Why the state is what it is.
  enum class Condition : std::uint8_t {VALID, NO_STATUS, STALE, INVALID};

  struct Evaluation
  {
    SafetyChannelState state;
    Condition condition {Condition::NO_STATUS};
    bool operator==(const Evaluation & other) const
    {
      return state == other.state && condition == other.condition;
    }
  };

  /// @brief Sets the \p timeout (s, > 0) and forgets any status.
  void configure(double timeout);

  /// @brief At \p now, a new status \p msg is found, published at \p sent. One from ahead of
  /// now counts from now; one further ahead than the timeout is of another time: stale.
  void received(const Status & msg, crom::Time sent, crom::Time now);

  /// @brief What was received last is not good any more, whatever its age.
  void expired() {fresh_ = false;}

  /// @brief Something that is no status was received, and \p why.
  void unreadable(const char * why);

  /// @brief The state to apply at \p now. A status that was too old once is not good again
  /// if time goes back: only another one is.
  Evaluation evaluate(crom::Time now);

  /// @brief The last status received, if any.
  [[nodiscard]] const std::optional<Status> & last_status() const {return last_;}

  /// @brief Why what was received last is invalid, or "".
  [[nodiscard]] const char * invalid_reason() const {return reason_.data();}

  /// @brief Why \p msg is invalid, or "".
  static std::string invalid_reason(const Status & msg);

private:
  // Room for why a status is invalid: written in real time, where nothing is allocated.
  using Reason = std::array<char, 120>;
  static Reason reason_of(const Status & msg);

  crom::Duration timeout_;
  std::optional<Status> last_;
  crom::Time last_time_;
  bool received_ {false};
  bool fresh_ {false};
  Reason reason_ {};
};

}  // namespace easynav::safety

#endif  // EASYNAV_SYSTEM__SAFETY__SAFETYCHANNELMONITOR_HPP_
