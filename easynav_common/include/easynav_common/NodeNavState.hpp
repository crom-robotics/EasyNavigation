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
/// \brief The views of the navigation state a node works with: one per cycle of its own.

#ifndef EASYNAV_COMMON__NODENAVSTATE_HPP_
#define EASYNAV_COMMON__NODENAVSTATE_HPP_

#include <string>
#include <utility>

#include "easynav_common/types/NavState.hpp"

namespace easynav
{

/**
 * @class NodeNavState
 * @brief What a node of EasyNav has of the navigation state: a view for its real-time cycle
 * and a view for the one that is not, both written as the node.
 *
 * A node alone (in a test) has a state of its own; the system gives every node the same one
 * with use(), before they are configured. Each cycle of the node starts with begin() of its
 * view: what the step reads from then on holds still until the step ends.
 */
class NodeNavState
{
public:
  /// @param owner The name of the node: who it writes as.
  explicit NodeNavState(std::string owner)
  : owner_(std::move(owner))
  {
    use(NavState());
  }

  /// @brief Makes `state` the state of the node: the same one for every node of EasyNav.
  void use(const NavState & state)
  {
    main_ = state.view(owner_);
    rt_ = state.view(owner_);
  }

  /// @brief The view of the cycle that is not real-time, as it is.
  [[nodiscard]] NavState & main() {return main_;}

  /// @brief The view of the real-time cycle, as it is.
  [[nodiscard]] NavState & rt() {return rt_;}

  /// @brief The view of the cycle that is not real-time, at the start of a step of it.
  [[nodiscard]] NavState & begin()
  {
    main_.begin_cycle();
    return main_;
  }

  /// @brief The view of the real-time cycle, at the start of a step of it.
  [[nodiscard]] NavState & begin_rt()
  {
    rt_.begin_cycle();
    return rt_;
  }

private:
  std::string owner_;
  NavState main_;
  NavState rt_;
};

}  // namespace easynav

#endif  // EASYNAV_COMMON__NODENAVSTATE_HPP_
