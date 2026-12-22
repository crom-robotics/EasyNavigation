// Copyright 2025 Intelligent Robotics Lab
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

#include <atomic>
#include <optional>
#include <string>

#include "easynav_core/VelocityCommand.hpp"

namespace easynav
{

namespace
{

// The keys of a source and how many proposals it made. Built once: these calls run in every
// real-time cycle, where a key longer than the small-string buffer would allocate.
struct Source
{
  explicit Source(const std::string & name)
  : proposal("cmd_vel.proposal." + name), taken(proposal + ".taken") {}
  const std::string proposal;
  const std::string taken;
  std::atomic<std::uint64_t> proposals {0};
};

Source & of(VelocitySource source)
{
  static Source controller {"controller"};
  static Source takeover {"takeover"};
  static Source override_all {"override"};
  switch (source) {
    case VelocitySource::TAKEOVER: return takeover;
    case VelocitySource::OVERRIDE: return override_all;
    case VelocitySource::CONTROLLER:
    default: return controller;
  }
}

// The proposal of `source` nobody took yet, if any.
const VelocityProposal * pending(const NavState & nav_state, const Source & source)
{
  if (!nav_state.has(source.proposal)) {
    return nullptr;
  }
  const auto & proposal = nav_state.get<VelocityProposal>(source.proposal);
  const bool taken = nav_state.has(source.taken) &&
    nav_state.get<std::uint64_t>(source.taken) >= proposal.number;
  return taken ? nullptr : &proposal;
}

}  // namespace

namespace velocity_command
{

void propose(
  NavState & nav_state, VelocitySource source,
  const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  Source & from = of(source);
  nav_state.set(from.proposal, VelocityProposal{++from.proposals, cmd});
}

std::optional<crom::geometry_msgs::msg::TwistStamped> peek(
  const NavState & nav_state, VelocitySource source)
{
  const VelocityProposal * proposal = pending(nav_state, of(source));
  return proposal != nullptr ? std::optional(proposal->cmd) : std::nullopt;
}

std::optional<crom::geometry_msgs::msg::TwistStamped> take(
  NavState & nav_state, VelocitySource source)
{
  const Source & from = of(source);
  const VelocityProposal * proposal = pending(nav_state, from);
  if (proposal == nullptr) {
    return std::nullopt;
  }
  nav_state.set(from.taken, proposal->number);
  return proposal->cmd;
}

}  // namespace velocity_command

}  // namespace easynav
