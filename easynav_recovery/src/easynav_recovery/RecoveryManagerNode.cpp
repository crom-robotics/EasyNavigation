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

#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "easynav_core/VelocityCommand.hpp"
#include "easynav_recovery/RecoveryManagerNode.hpp"

namespace easynav
{

RecoveryManagerNode::RecoveryManagerNode(const NodeArguments & arguments)
: crom::Component(make_component("recovery_node", arguments))
{
  loader_ = std::make_unique<pluginlib::ClassLoader<RecoveryManagerBase>>(
    "easynav_core", "easynav::RecoveryManagerBase");
}

RecoveryManagerNode::~RecoveryManagerNode()
{
  set_manager(nullptr);
}

double
RecoveryManagerNode::get_frequency()
{
  return param(std::string(kManagerName) + ".freq", 10.0).get();
}

bool
RecoveryManagerNode::on_transition(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure:
      return configure_or_undo([this] {return on_configure();}, [this] {on_cleanup();});
    case crom::Transition::Activate: return on_activate();
    case crom::Transition::Deactivate: return on_deactivate();
    case crom::Transition::Cleanup: return on_cleanup();
    // The error processing of ROS 2 (a fault): what was configured goes, as a cleanup.
    case crom::Transition::Error: return on_deactivate() && on_cleanup();
    case crom::Transition::Shutdown:
      on_cleanup();
      return true;
  }
  return false;
}

bool
RecoveryManagerNode::on_configure()
{
  const std::string plugin =
    param(std::string(kManagerName) + ".plugin", std::string(kDefaultManager)).get();

  info("Loading recovery manager [%s]", plugin.c_str());

  // What the recovery system proposes to the controller node, of any manager: made before
  // anything runs.
  velocity_command::declare_proposals(nav_state_.main(), VelocitySource::TAKEOVER);
  velocity_command::declare_proposals(nav_state_.main(), VelocitySource::OVERRIDE);

  std::shared_ptr<RecoveryManagerBase> manager;
  try {
    manager = loader_->createSharedInstance(plugin);
    manager->set_system_actions(system_actions_);
    manager->initialize(*this, kManagerName, nav_state_.main());
  } catch (const std::exception & e) {
    error("Unable to load recovery manager [%s]: %s", plugin.c_str(), e.what());
    return false;
  }

  set_manager(manager);
  info("Loaded recovery manager [%s]", plugin.c_str());
  return true;
}

bool
RecoveryManagerNode::on_activate()
{
  if (auto manager = get_recovery_manager()) {
    manager->on_activate();
  }
  return true;
}

bool
RecoveryManagerNode::on_deactivate()
{
  if (auto manager = get_recovery_manager()) {
    manager->on_deactivate();
  }
  return true;
}

bool
RecoveryManagerNode::on_cleanup()
{
  set_manager(nullptr);
  return true;
}

void
RecoveryManagerNode::cycle(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin();
  if (auto manager = get_recovery_manager()) {
    manager->internal_update(cycle, nav_state);
  }
}

bool
RecoveryManagerNode::cycle_rt(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin_rt();
  auto manager = get_recovery_manager();
  return manager ? manager->internal_update_rt(cycle, nav_state) : false;
}

void
RecoveryManagerNode::set_system_actions(std::weak_ptr<SystemActions> actions)
{
  system_actions_ = actions;
  if (auto manager = get_recovery_manager()) {
    manager->set_system_actions(actions);
  }
}

std::shared_ptr<RecoveryManagerBase>
RecoveryManagerNode::get_recovery_manager() const
{
  // Changed only in transitions, when no step of any loop runs (CROM D-87): no lock.
  return manager_;
}

void
RecoveryManagerNode::set_manager(std::shared_ptr<RecoveryManagerBase> manager)
{
  bool released = false;
  released = manager_ && !manager;
  manager_ = std::move(manager);
  // A recovery system that goes away cannot release a hold it left on the mission's progress.
  if (released) {
    if (auto actions = system_actions_.lock()) {
      actions->hold_mission_progress(false);
    }
  }
}

}  // namespace easynav
