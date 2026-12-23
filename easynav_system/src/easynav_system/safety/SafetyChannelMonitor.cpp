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
/// \brief Implementation of the SafetyChannelMonitor class.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>

#include "easynav_system/safety/SafetyChannelMonitor.hpp"

namespace easynav::safety
{

void
SafetyChannelMonitor::configure(double timeout)
{
  timeout_ = crom::Duration::from_seconds(timeout);
  last_.reset();
  received_ = false;
  fresh_ = false;
  reason_.front() = '\0';
}

void
SafetyChannelMonitor::received(const Status & msg, crom::Time sent, crom::Time now)
{
  last_ = msg;
  last_time_ = std::min(sent, now);
  received_ = true;
  fresh_ = sent - now <= timeout_;
  reason_ = reason_of(msg);
}

void
SafetyChannelMonitor::unreadable(const char * why)
{
  last_.reset();
  received_ = true;
  fresh_ = false;
  std::snprintf(reason_.data(), reason_.size(), "it cannot be read: %s", why);
}

SafetyChannelMonitor::Evaluation
SafetyChannelMonitor::evaluate(crom::Time now)
{
  // From ahead of now: time went back since it was received.
  fresh_ = fresh_ && !(now < last_time_) && !(now - last_time_ > timeout_);

  Evaluation evaluation;
  if (!received_) {
    evaluation.condition = Condition::NO_STATUS;
  } else if (reason_.front() != '\0') {
    evaluation.condition = Condition::INVALID;
  } else if (!fresh_) {
    evaluation.condition = Condition::STALE;
  } else {
    evaluation.condition = Condition::VALID;
  }

  // Nothing says the robot may move: a protective stop.
  if (evaluation.condition != Condition::VALID) {
    evaluation.state.status_lost = true;
    evaluation.state.protective_stop = true;
    return evaluation;
  }
  evaluation.state.protective_stop = last_->protective_stop;
  if (last_->speed_limited) {
    evaluation.state.max_linear_vel = last_->max_linear_vel;
    evaluation.state.max_angular_vel = last_->max_angular_vel;
  }
  return evaluation;
}

std::string
SafetyChannelMonitor::invalid_reason(const Status & msg)
{
  return reason_of(msg).data();
}

SafetyChannelMonitor::Reason
SafetyChannelMonitor::reason_of(const Status & msg)
{
  Reason reason {};
  // The limits are not looked at unless they apply.
  if (!msg.speed_limited) {
    return reason;
  }
  for (const auto & [name, value] : {
      std::pair<const char *, double>{"max_linear_vel", msg.max_linear_vel},
      std::pair<const char *, double>{"max_angular_vel", msg.max_angular_vel}})
  {
    if (!std::isfinite(value) || value < 0.0) {
      std::snprintf(reason.data(), reason.size(), "%s = %g (speed_limited: >= 0)", name, value);
      break;
    }
  }
  return reason;
}

}  // namespace easynav::safety
