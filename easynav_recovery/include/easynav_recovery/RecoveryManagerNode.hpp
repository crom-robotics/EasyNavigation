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
/// \brief Declaration of RecoveryManagerNode, the node that hosts the recovery system.

#ifndef EASYNAV_RECOVERY__RECOVERYMANAGERNODE_HPP_
#define EASYNAV_RECOVERY__RECOVERYMANAGERNODE_HPP_

#include <memory>
#include <optional>

#include "pluginlib/class_loader.hpp"

#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/Transitions.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"
#include "easynav_core/SystemActions.hpp"

namespace easynav
{

/**
 * @class RecoveryManagerNode
 * @brief The node of EasyNav that hosts the recovery system: the component "recovery_node".
 *
 * It loads one recovery manager plugin ("recovery_manager.plugin"; the dummy one, which does
 * nothing, unless another is configured) and runs its two updates, each in a stage of its
 * own: the real-time one in the cycles "rt" of the component, in every cycle of the
 * real-time loop, right before the velocity command is published (an emergency command is
 * never later than one of those cycles), and the other in its main cycles, at
 * "recovery_manager.freq", after the rest of EasyNav has run. The recovery system reads what
 * the rest left in the navigation state, and proposes its velocity commands there, as
 * "cmd_vel.proposal.takeover" and "cmd_vel.proposal.override".
 */
class RecoveryManagerNode : public crom::Component
{
public:
  static constexpr char kManagerName[] = "recovery_manager";
  static constexpr char kDefaultManager[] = "easynav_recovery/DummyRecoveryManager";

  explicit RecoveryManagerNode(const NodeArguments & arguments = std::nullopt);

  RecoveryManagerNode(const RecoveryManagerNode &) = delete;
  RecoveryManagerNode & operator=(const RecoveryManagerNode &) = delete;

  /// @brief Its code for the transitions of EasyNav's life cycle, which it follows (the
  /// system node leads it): CROM runs it in order, and never during a step.
  bool on_transition(crom::Transition transition);
  ~RecoveryManagerNode();

  /// @brief How often its other update runs: "recovery_manager.freq" (Hz).
  [[nodiscard]] double get_frequency();

  /// @brief Makes `state` the navigation state it works on: the one of the whole system.
  /// Before it is configured.
  void use_nav_state(const NavState & state) {nav_state_.use(state);}

  /// @brief Its views of the navigation state: one per cycle, written as "recovery_node".
  [[nodiscard]] NodeNavState & nav_state() {return nav_state_;}

  /// @brief One cycle of the recovery system that is not real-time.
  void cycle(crom::Cycle & cycle);

  /// @brief One real-time cycle of the recovery system.
  /// @return Whether it commanded the robot in this cycle.
  bool cycle_rt(crom::Cycle & cycle);

  /// @brief What the recovery system can ask of EasyNav: set by the system node.
  void set_system_actions(std::weak_ptr<SystemActions> actions);

  /// @brief The recovery manager loaded, if any.
  [[nodiscard]] std::shared_ptr<RecoveryManagerBase> get_recovery_manager() const;

protected:
  bool on_configure();
  bool on_activate();
  bool on_deactivate();
  bool on_cleanup();

private:
  void set_manager(std::shared_ptr<RecoveryManagerBase> manager);

  // Declared before manager_ so it is destroyed after it: the code of the instance lives
  // in the library this loader keeps open.
  std::unique_ptr<pluginlib::ClassLoader<RecoveryManagerBase>> loader_;
  std::shared_ptr<RecoveryManagerBase> manager_;
  std::weak_ptr<SystemActions> system_actions_;

  // Outlives the recovery managers: what one left is there after a configure again.
  NodeNavState nav_state_ {"recovery_node"};
};

}  // namespace easynav

#endif  // EASYNAV_RECOVERY__RECOVERYMANAGERNODE_HPP_
