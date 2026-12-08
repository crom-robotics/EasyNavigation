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
/// \brief Abstract base class for map management methods in Easy Navigation.

#ifndef EASYNAV_CORE__MAPSMANAGERBASE_HPP_
#define EASYNAV_CORE__MAPSMANAGERBASE_HPP_

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

/**
 * @class MapsManagerBase
 * @brief Base class for map management methods: they keep the maps the other components use (e.g. "map.dynamic") in the NavState, at
 * "<plugin>.freq".
 */
class MapsManagerBase : public MethodBase
{
public:
  MapsManagerBase() = default;
  virtual ~MapsManagerBase() = default;

  /// @brief Runs the method: what its node calls in every cycle of the plugin. A method
  /// that throws does not bring EasyNav down.
  void internal_update(crom::Cycle & cycle, NavState & nav_state);

protected:
  /// @brief The work of the method.
  /// @param cycle The cycle it runs in: its time, and its trace.
  virtual void update(crom::Cycle & cycle, NavState & nav_state) = 0;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__MAPSMANAGERBASE_HPP_
