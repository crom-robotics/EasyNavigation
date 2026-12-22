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
/// \brief What EasyNav knows, for people: each topic of what was the NavState, as text on
/// "<topic>/stringview".

#ifndef EASYNAV_SYSTEM__STRINGVIEWS_HPP_
#define EASYNAV_SYSTEM__STRINGVIEWS_HPP_

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

#include "crom/easynav_interfaces/msg/costmap.hpp"
#include "crom/easynav_interfaces/msg/navigation_state.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/occupancy_grid.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/TextView.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{

/// @name What each kind of message says, for people (the printers of the NavState).
/// @{
std::string to_text(const crom::nav_msgs::msg::Odometry & odom);
std::string to_text(const crom::nav_msgs::msg::Goals & goals);
std::string to_text(const crom::nav_msgs::msg::Path & path);
std::string to_text(const crom::nav_msgs::msg::OccupancyGrid & map);
std::string to_text(const crom::easynav_interfaces::msg::Costmap & costmap);
std::string to_text(const crom::easynav_interfaces::msg::NavigationState & state);
std::string to_text(const crom::geometry_msgs::msg::Twist & twist);
std::string to_text(const crom::geometry_msgs::msg::TwistStamped & twist);
std::string to_text(const PointPerceptions & perceptions);
/// @}

/**
 * @class StringViews
 * @brief The text of what EasyNav knows, each topic on "<topic>/stringview" (relative, in the
 * namespace of its component): what the NavState printers said, now one topic each.
 *
 * Made for people (the TUI shows every "stringview"), never for code: it runs in a stage of
 * the loop that is not real-time, and a view is only written when somebody reads it and
 * there is something new (or a new reader). Latched: who arrives later gets the last text.
 */
class StringViews
{
public:
  /// @param component Whose namespace the topics are in.
  /// @param stamped_cmd_vel Whether the command goes out on "cmd_vel_stamped".
  /// @param perception_topics The topics the sensors write their points on, one per group
  /// ("perceptions/points" for the sensors without one).
  StringViews(
    crom::Component & component, bool stamped_cmd_vel,
    const std::vector<std::string> & perception_topics = {kPointPerceptionsTopic});

  /// @brief Writes the views somebody reads, of what changed. In a cycle that is not
  /// real-time: it formats text.
  void update(crom::Cycle & cycle);

  /// @brief The topics with a view, in order.
  [[nodiscard]] std::vector<std::string> topics() const;

private:
  struct View
  {
    // The text of what arrived since the last call; empty if nothing did. With `again`,
    // the last there is, new or not (for a reader that just came).
    std::function<std::optional<std::string>(bool again)> render;
    TextView out;
  };

  template<typename T>
  void add(const std::string & topic);

  crom::Component & component_;
  std::vector<View> views_;
};

}  // namespace easynav

#endif  // EASYNAV_SYSTEM__STRINGVIEWS_HPP_
