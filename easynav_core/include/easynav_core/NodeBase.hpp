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
/// \brief Declaration of NodeBase, what the nodes of EasyNav have in common.

#ifndef EASYNAV_CORE__NODEBASE_HPP_
#define EASYNAV_CORE__NODEBASE_HPP_

#include <exception>
#include <optional>
#include <string>
#include <vector>

#include "crom/crom.hpp"

namespace easynav
{

/// @brief The command line the component of a node is made with; none: the one of the
/// process. Tests give each node its parameters with it.
using NodeArguments = std::optional<std::vector<std::string>>;

/**
 * @class NodeBase
 * @brief A node of EasyNav: a CROM component, and what is asked of it as EasyNav is taken
 * through its life cycle.
 *
 * EasyNav has one life cycle, the one of its system node: the components of the other nodes
 * follow it (crom::Component::follow()), so their cycles run while EasyNav is active. The
 * system node is the one that runs code for the transitions: there it calls configure(),
 * activate(), deactivate(), cleanup() and shutdown() of each node, in its order. What a
 * node does in each is in its on_*() hooks; an exception in one of them counts as a refusal.
 *
 * A node says how often each of its works runs (the rates of its plugins), and the system
 * makes a stage of each of them in one of its two sequences: CROM keeps those rates and
 * counts every cycle.
 */
class NodeBase
{
public:
  /// @brief Where a node is, as the system took it there.
  enum class State {UNCONFIGURED, INACTIVE, ACTIVE, FINALIZED};

  NodeBase(const std::string & name, const NodeArguments & arguments)
  : name_(name),
    component_(arguments ? crom::Component(name, "/", *arguments) : crom::Component(name))
  {}

  virtual ~NodeBase() = default;
  NodeBase(const NodeBase &) = delete;
  NodeBase & operator=(const NodeBase &) = delete;

  [[nodiscard]] const std::string & get_name() const {return name_;}

  /// @brief The component of the node: its parameters, its inputs and outputs, its cycles.
  [[nodiscard]] crom::Component & component() {return component_;}

  [[nodiscard]] State get_state() const {return state_;}

  /// @brief From unconfigured to inactive. False, and it stays unconfigured, if it cannot.
  bool configure() {return change(State::UNCONFIGURED, State::INACTIVE, &NodeBase::on_configure);}

  /// @brief From inactive to active.
  bool activate() {return change(State::INACTIVE, State::ACTIVE, &NodeBase::on_activate);}

  /// @brief From active to inactive.
  bool deactivate() {return change(State::ACTIVE, State::INACTIVE, &NodeBase::on_deactivate);}

  /// @brief From inactive to unconfigured.
  bool cleanup() {return change(State::INACTIVE, State::UNCONFIGURED, &NodeBase::on_cleanup);}

  /// @brief From any state to finalized: the node is over.
  void shutdown()
  {
    if (state_ == State::FINALIZED) {
      return;
    }
    try {
      on_shutdown();
    } catch (const std::exception & e) {
      component_.error("[%s] exception while shutting down: %s", name_.c_str(), e.what());
    } catch (...) {
      component_.error("[%s] unknown exception while shutting down", name_.c_str());
    }
    state_ = State::FINALIZED;
  }

protected:
  /// @brief Sets the node up (loads its plugins, opens its inputs and outputs).
  virtual bool on_configure() {return true;}
  virtual bool on_activate() {return true;}
  virtual bool on_deactivate() {return true;}
  /// @brief Releases what on_configure() set up. Also called when a transition throws.
  virtual bool on_cleanup() {return true;}
  virtual void on_shutdown() {on_cleanup();}

private:
  bool change(State from, State to, bool (NodeBase::* hook)())
  {
    if (state_ != from) {
      return false;
    }
    try {
      if ((this->*hook)()) {
        state_ = to;
        return true;
      }
      return false;
    } catch (const std::exception & e) {
      component_.error("[%s] exception in a transition: %s", name_.c_str(), e.what());
    } catch (...) {
      component_.error("[%s] unknown exception in a transition", name_.c_str());
    }
    // What broke half way is not left half set up.
    try {
      on_cleanup();
    } catch (...) {
    }
    state_ = State::UNCONFIGURED;
    return false;
  }

  std::string name_;
  crom::Component component_;
  State state_ {State::UNCONFIGURED};
};

}  // namespace easynav

#endif  // EASYNAV_CORE__NODEBASE_HPP_
