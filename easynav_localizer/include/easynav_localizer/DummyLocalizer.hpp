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
/// \brief Declaration of the DummyLocalizer class, a default plugin implementation for
/// localization.

#ifndef EASYNAV_LOCALIZER__DUMMYLOCALIZER_HPP_
#define EASYNAV_LOCALIZER__DUMMYLOCALIZER_HPP_

#include <cstdint>
#include <optional>

#include "crom/crom.hpp"

#include "easynav_core/LocalizerMethodBase.hpp"

namespace easynav
{

/**
 * @class DummyLocalizer
 * @brief A default "do-nothing" implementation of LocalizerMethodBase.
 *
 * This class complies with the localization interface but does not perform real computation.
 * It is intended as a placeholder, fallback, or example plugin.
 */
class DummyLocalizer : public easynav::LocalizerMethodBase
{
public:
  /// @brief Default constructor.
  DummyLocalizer() = default;

  /// @brief Default destructor.
  ~DummyLocalizer() = default;

  /**
   * @brief Plugin-specific initialization logic.
   */
  void on_initialize() override;

  /**
   * @brief Update the localization using the current navigation state.
   *
   * This dummy version performs no actual computation.
   *
   * @param nav_state The current navigation state.
   */
  void update_rt(crom::Cycle & cycle, NavState & nav_state) override;

  /**
   * @brief Update the localization using the current navigation state.
   *
   * This dummy version performs no actual computation.
   *
   * @param nav_state The current navigation state.
   */
  void update(crom::Cycle & cycle, NavState & nav_state) override;

private:
  // Tells where the odometry frame is in the map: the identity. One for each of the two
  // threads that tell it.
  void tell(crom::TfBroadcaster & tf, std::int64_t now_ns);

  std::optional<crom::TfBroadcaster> tf_rt_;
  std::optional<crom::TfBroadcaster> tf_;

  double cycle_time_rt_ {0.0};
  double cycle_time_nort_ {0.0};
};

}  // namespace easynav

#endif  // EASYNAV_LOCALIZER__DUMMYLOCALIZER_HPP_
