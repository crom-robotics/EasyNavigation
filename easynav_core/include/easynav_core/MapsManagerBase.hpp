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

/// \file
/// \brief Abstract base class for map managers in Easy Navigation.

#ifndef EASYNAV_CORE__MAPSMANAGERBASE_HPP_
#define EASYNAV_CORE__MAPSMANAGERBASE_HPP_

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

/**
 * @class MapsManagerBase
 * @brief Base class for map managers: they keep the maps and leave them in the navigation
 * state ("map" and others of their own).
 */
class MapsManagerBase : public MethodBase
{
public:
  MapsManagerBase() = default;
  virtual ~MapsManagerBase() = default;

protected:
  /// @brief The rates it counts and tells.
  [[nodiscard]] CountedRates counted_rates() const override {return {false, true};}

public:
  /// @brief Runs update() in `cycle`: called by the node, in its stage.
  void internal_update(crom::Cycle & cycle, NavState & nav_state);

protected:
  /// @brief Updates the maps with what the navigation state has: perceptions, pose.
  virtual void update(NavState & nav_state) = 0;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__MAPSMANAGERBASE_HPP_
