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
/// \brief Implementation of the SafetyDevices class.

#include <algorithm>
#include <string>

#include "easynav_system/safety/SafetyDevices.hpp"

namespace easynav::safety
{

namespace
{
constexpr char kTooMany[] = "more than 8 devices speak on the safety channel";
}  // namespace

void
SafetyDevices::configure(double timeout)
{
  timeout_ = timeout;
  devices_.clear();
  devices_.reserve(kMost);
  last_ = 0;
  too_many_ = false;
  unreadable_ = false;
}

SafetyDevices::Device *
SafetyDevices::device_of(const Status & msg, std::uint64_t writer, crom::Time now)
{
  const std::string & name = msg.header.frame_id;
  for (auto & device : devices_) {
    if (name.empty() ? device.name.empty() && device.writer == writer : device.name == name) {
      device.writer = writer;
      return &device;
    }
  }
  if (name.empty()) {
    for (auto & device : devices_) {
      if (device.name.empty() && device.monitor.evaluate(now).condition == Condition::STALE) {
        device.writer = writer;
        return &device;
      }
    }
  }
  if (devices_.size() == kMost) {
    return nullptr;
  }
  auto & device = devices_.emplace_back();
  device.name = name;
  device.writer = writer;
  device.monitor.configure(timeout_);
  return &device;
}

void
SafetyDevices::received(
  const Status & msg, std::uint64_t writer, crom::Time sent, crom::Time now)
{
  unreadable_ = false;
  Device * const device = device_of(msg, writer, now);
  if (device == nullptr) {
    too_many_ = true;
    return;
  }
  last_ = static_cast<std::size_t>(device - devices_.data());
  device->monitor.received(msg, sent, now);
}

void
SafetyDevices::expired()
{
  if (last_ < devices_.size()) {
    devices_[last_].monitor.expired();
  }
}

void
SafetyDevices::unreadable(const char * why)
{
  unread_.unreadable(why);
  unreadable_ = true;
}

SafetyDevices::Evaluation
SafetyDevices::evaluate(crom::Time now)
{
  Evaluation all;
  if (unreadable_ || too_many_) {
    all.condition = Condition::INVALID;
    all.state.status_lost = true;
    all.state.protective_stop = true;
    return all;
  }
  if (devices_.empty()) {
    all.state.status_lost = true;
    all.state.protective_stop = true;
    return all;
  }

  all.condition = Condition::VALID;
  all.device = 0;
  // How much each imposes: a lost one, a stop, a limit, nothing. The first of the most.
  int most = 0;
  for (std::size_t i = 0; i < devices_.size(); ++i) {
    const auto one = devices_[i].monitor.evaluate(now);
    const bool slower = one.state.max_linear_vel < all.state.max_linear_vel ||
      one.state.max_angular_vel < all.state.max_angular_vel;
    all.state.protective_stop = all.state.protective_stop || one.state.protective_stop;
    all.state.status_lost = all.state.status_lost || one.state.status_lost;
    all.state.max_linear_vel = std::min(all.state.max_linear_vel, one.state.max_linear_vel);
    all.state.max_angular_vel = std::min(all.state.max_angular_vel, one.state.max_angular_vel);
    const int imposes = one.state.status_lost ? 3 : one.state.protective_stop ? 2 : slower ? 1 : 0;
    if (imposes > most || (imposes == 1 && most == 1)) {
      most = imposes;
      all.condition = one.condition;
      all.device = static_cast<int>(i);
    }
  }
  return all;
}

const SafetyDevices::Device *
SafetyDevices::at(int device) const
{
  const bool known = device >= 0 && static_cast<std::size_t>(device) < devices_.size();
  return known ? &devices_[static_cast<std::size_t>(device)] : nullptr;
}

const char *
SafetyDevices::name(int device) const
{
  return at(device) != nullptr ? at(device)->name.c_str() : "";
}

const SafetyDevices::Status *
SafetyDevices::last_status(int device) const
{
  const Device * const known = at(device);
  return known != nullptr && known->monitor.last_status() ? &*known->monitor.last_status() :
         nullptr;
}

const char *
SafetyDevices::invalid_reason(int device) const
{
  if (unreadable_) {return unread_.invalid_reason();}
  if (too_many_) {return kTooMany;}
  return at(device) != nullptr ? at(device)->monitor.invalid_reason() : "";
}

}  // namespace easynav::safety
