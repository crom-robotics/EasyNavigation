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

#include "easynav_system/StringViews.hpp"

#include <cmath>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"

namespace easynav
{

namespace
{

std::string stamp_of(const crom::builtin_interfaces::msg::Time & stamp)
{
  std::ostringstream ret;
  ret << std::fixed << std::setprecision(3) << "{ " << to_time(stamp).seconds() << " } ";
  return ret.str();
}

std::string twist_text(const crom::geometry_msgs::msg::Twist & twist)
{
  std::ostringstream ret;
  ret << "Twist with (" << twist.linear.x << ", " << twist.linear.y << ", " << twist.linear.z <<
    ") (" << twist.angular.x << ", " << twist.angular.y << ", " << twist.angular.z << ")";
  return ret.str();
}

double length_of(const crom::nav_msgs::msg::Path & path)
{
  double length = 0.0;
  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    length += std::hypot(b.x - a.x, b.y - a.y, b.z - a.z);
  }
  return length;
}

}  // namespace

std::string to_text(const crom::nav_msgs::msg::Odometry & odom)
{
  const auto & p = odom.pose.pose.position;
  std::ostringstream ret;
  ret << stamp_of(odom.header.stamp) << std::fixed << std::setprecision(3) <<
    "Odometry with pose: (x: " << p.x << ", y: " << p.y << ", z: " << p.z << ", yaw: " <<
    get_yaw(odom.pose.pose.orientation) << ") in frame [" << odom.header.frame_id << "]";
  return ret.str();
}

std::string to_text(const crom::nav_msgs::msg::Goals & goals)
{
  std::ostringstream ret;
  ret << stamp_of(goals.header.stamp) << "Goals " << goals.goals.size() << " with :";
  for (const auto & goal : goals.goals) {
    ret << "\n\t--> (" << goal.pose.position.x << ", " << goal.pose.position.y << ")";
  }
  return ret.str();
}

std::string to_text(const crom::nav_msgs::msg::Path & path)
{
  std::ostringstream ret;
  ret << stamp_of(path.header.stamp) << "Path with " << path.poses.size() <<
    " poses and length " << std::fixed << std::setprecision(2) << length_of(path) << " m.";
  return ret.str();
}

std::string to_text(const crom::nav_msgs::msg::OccupancyGrid & map)
{
  std::ostringstream ret;
  ret << stamp_of(map.header.stamp) << "Map of (" << map.info.width << " x " <<
    map.info.height << ") with resolution " << map.info.resolution << " in frame [" <<
    map.header.frame_id << "]";
  return ret.str();
}

std::string to_text(const crom::easynav_interfaces::msg::Costmap & costmap)
{
  std::ostringstream ret;
  ret << stamp_of(costmap.header.stamp) << "Costmap2D of (" << costmap.width << " x " <<
    costmap.height << ") with resolution " << costmap.resolution << " in frame [" <<
    costmap.header.frame_id << "]";
  return ret.str();
}

std::string to_text(const crom::easynav_interfaces::msg::NavigationState & state)
{
  std::ostringstream ret;
  ret << stamp_of(state.header.stamp) << "State " <<
    (state.state == crom::easynav_interfaces::msg::NavigationState::IDLE ? "IDLE" : "ACTIVE") <<
    (state.paused ? " (paused)" : "") << ", tolerances: " << state.position_tolerance <<
    " m, " << state.height_tolerance << " m in height, " << state.angle_tolerance << " rad";
  return ret.str();
}

std::string to_text(const crom::geometry_msgs::msg::Twist & twist)
{
  return twist_text(twist);
}

std::string to_text(const crom::geometry_msgs::msg::TwistStamped & twist)
{
  return stamp_of(twist.header.stamp) + twist_text(twist.twist);
}

std::string to_text(const PointPerceptions & perceptions)
{
  std::ostringstream ret;
  ret << perceptions.size() << " sensors";
  for (const auto & perception : perceptions) {
    ret << std::fixed << std::setprecision(3) << "\n\t{ " << perception->stamp.seconds() <<
      " } PointPerception with " << perception->data.size() << " points in frame [" <<
      perception->frame_id << "]";
  }
  return ret.str();
}

template<typename T>
void
StringViews::add(const std::string & topic)
{
  auto in = std::make_shared<crom::In<T>>(component_.connect_in<T>(topic));
  crom::Options latched;
  latched.transient_local = true;
  views_.push_back(
    View{topic, [in](bool again) -> std::optional<std::string> {
        const bool fresh = in->updated();
        const T * message = in->get();
        if (message == nullptr || (!fresh && !again)) {
          return std::nullopt;
        }
        return to_text(*message);
      },
      component_.connect_out<crom::std_msgs::msg::String>(topic + kStringViewSuffix, latched)});
}

StringViews::StringViews(crom::Component & component, bool stamped_cmd_vel)
: component_(component)
{
  // Relative: in the namespace of the component, as the topics they show.
  add<crom::nav_msgs::msg::Odometry>("odometry/filtered");
  add<crom::nav_msgs::msg::Goals>("goals");
  add<crom::nav_msgs::msg::Path>("plan");
  add<crom::nav_msgs::msg::OccupancyGrid>("map");
  // Not "global_costmap/costmap": that one is only made when somebody reads it.
  add<crom::easynav_interfaces::msg::Costmap>("global_costmap/costmap_raw");
  add<crom::easynav_interfaces::msg::NavigationState>("navigation_state");
  if (stamped_cmd_vel) {
    add<crom::geometry_msgs::msg::TwistStamped>("cmd_vel_stamped");
  } else {
    add<crom::geometry_msgs::msg::Twist>("cmd_vel");
  }
  add<crom::geometry_msgs::msg::TwistStamped>("cmd_vel_takeover");
  add<crom::geometry_msgs::msg::TwistStamped>("cmd_vel_override");

  // One writer per sensor: what each one has now.
  auto points = std::make_shared<PointPerceptionsReader>(component_);
  crom::Options latched;
  latched.transient_local = true;
  views_.push_back(
    View{kPointPerceptionsTopic, [points](bool) -> std::optional<std::string> {
        return to_text(points->read());
      },
      component_.connect_out<crom::std_msgs::msg::String>(
        std::string(kPointPerceptionsTopic) + kStringViewSuffix, latched)});
}

void
StringViews::update(crom::Cycle & cycle)
{
  auto traced = cycle.span("stringviews");
  for (auto & view : views_) {
    // Nobody reads it: nothing is formatted. A reader that just came gets the last text.
    const std::size_t readers = view.out.readers();
    const bool newcomer = readers > view.readers;
    view.readers = readers;
    if (readers == 0) {
      continue;
    }
    try {
      if (auto text = view.render(newcomer)) {
        crom::std_msgs::msg::String message;
        message.data = std::move(*text);
        view.out.set(message);
      }
    } catch (const std::exception & e) {
      // For people: what cannot be shown now is shown in a later cycle.
      static crom::Throttle rarely(std::chrono::seconds(5));
      if (rarely()) {
        component_.warn("The view of %s could not be written: %s", view.topic.c_str(), e.what());
      }
    }
  }
}

std::vector<std::string>
StringViews::topics() const
{
  std::vector<std::string> topics;
  for (const auto & view : views_) {
    topics.push_back(view.topic);
  }
  return topics;
}

}  // namespace easynav
