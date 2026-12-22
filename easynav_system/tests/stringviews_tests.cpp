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
/// \brief The text of what EasyNav knows, on "<topic>/stringview": what it says, when it is
/// written and where.

#include <algorithm>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_system/StringViews.hpp"

using easynav::testing::Parameters;

namespace
{

crom::nav_msgs::msg::Path path_of(std::size_t poses)
{
  crom::nav_msgs::msg::Path path;
  path.header.stamp = easynav::to_stamp(crom::Time::from_nanoseconds(12'500'000'000));
  path.header.frame_id = "map";
  for (std::size_t i = 0; i < poses; ++i) {
    crom::geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = static_cast<double>(i);
    path.poses.push_back(pose);
  }
  return path;
}

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

}  // namespace

class StringViewsTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
};

TEST_F(StringViewsTest, EachKindOfMessageSaysWhatItsPrinterSaid)
{
  EXPECT_EQ(easynav::to_text(path_of(3)), "{ 12.500 } Path with 3 poses and length 2.00 m.");
  EXPECT_EQ(easynav::to_text(path_of(0)), "{ 12.500 } Path with 0 poses and length 0.00 m.");

  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "map";
  odom.pose.pose.position.x = 1.0;
  odom.pose.pose.orientation.w = 1.0;
  EXPECT_EQ(
    easynav::to_text(odom),
    "{ 0.000 } Odometry with pose: (x: 1.000, y: 0.000, z: 0.000, yaw: 0.000) in frame [map]");

  crom::nav_msgs::msg::Goals goals;
  goals.goals.resize(2);
  goals.goals[1].pose.position.x = 3.0;
  const auto said = easynav::to_text(goals);
  EXPECT_TRUE(contains(said, "Goals 2 with :")) << said;
  EXPECT_TRUE(contains(said, "--> (3, 0)")) << said;

  crom::easynav_interfaces::msg::Costmap costmap;
  costmap.width = 374;
  costmap.height = 227;
  costmap.resolution = 0.05;
  EXPECT_TRUE(contains(easynav::to_text(costmap), "Costmap2D of (374 x 227) with resolution 0.05"));

  crom::easynav_interfaces::msg::NavigationState state;
  state.state = crom::easynav_interfaces::msg::NavigationState::ACTIVE;
  state.paused = true;
  EXPECT_TRUE(contains(easynav::to_text(state), "State ACTIVE (paused)"));
  state.state = crom::easynav_interfaces::msg::NavigationState::IDLE;
  state.paused = false;
  EXPECT_TRUE(contains(easynav::to_text(state), "State IDLE,"));

  crom::geometry_msgs::msg::Twist twist;
  twist.linear.x = 0.5;
  EXPECT_EQ(easynav::to_text(twist), "Twist with (0.5, 0, 0) (0, 0, 0)");

  easynav::PointPerceptions perceptions;
  EXPECT_EQ(easynav::to_text(perceptions), "0 sensors");
}

TEST_F(StringViewsTest, AViewIsWrittenOnlyForWhoReadsItAndWhenThereIsSomethingNew)
{
  crom::Component system("system_node", "/robot1", Parameters().arguments());
  easynav::StringViews views(system, false);
  crom::Component outside("outside", "/", Parameters().arguments());
  auto plan = outside.connect_out<crom::nav_msgs::msg::Path>("/robot1/plan");
  const auto step = [&](crom::Cycle & c) {views.update(c);};
  const auto update = [&] {easynav::testing::in_cycles(system, step);};

  // Nobody reads its view: nothing is written.
  plan.set(path_of(3));
  update();
  auto view = outside.connect_in<crom::std_msgs::msg::String>("/robot1/plan/stringview");
  EXPECT_EQ(view.get(), nullptr);
  // A reader that comes gets the text of what there is, in the namespace of the system.
  update();
  ASSERT_NE(view.get(), nullptr);
  EXPECT_EQ(view.get()->data, "{ 12.500 } Path with 3 poses and length 2.00 m.");
  // Nothing new: nothing written again.
  update();
  EXPECT_FALSE(view.updated());
  // Something new: its text.
  plan.set(path_of(1));
  update();
  EXPECT_TRUE(view.updated());
  EXPECT_EQ(view.get()->data, "{ 12.500 } Path with 1 poses and length 0.00 m.");

  // Latched: whoever comes later finds the last text without waiting for a change.
  crom::Options latched;
  latched.transient_local = true;
  auto late = outside.connect_in<crom::std_msgs::msg::String>("/robot1/plan/stringview", latched);
  ASSERT_NE(late.get(), nullptr);
  EXPECT_EQ(late.get()->data, view.get()->data);
}

TEST_F(StringViewsTest, ThePointsViewSaysWhatEachSensorHasNow)
{
  crom::Component system("system_node", "/", Parameters().arguments());
  easynav::StringViews views(system, false);
  crom::Component lasers("lasers", "/", Parameters().arguments());
  auto front = lasers.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    "/perceptions/points", crom::Options::with_capacity(1024 * 1024));
  crom::Component cameras("cameras", "/", Parameters().arguments());
  auto back = cameras.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    "/perceptions/points", crom::Options::with_capacity(1024 * 1024));
  auto cloud = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(5, 1));
  cloud.header.frame_id = "front";
  front.set(cloud);
  cloud = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(2, 1));
  cloud.header.frame_id = "back";
  back.set(cloud);

  auto view = lasers.connect_in<crom::std_msgs::msg::String>("/perceptions/points/stringview");
  easynav::testing::in_cycles(system, [&](crom::Cycle & c) {views.update(c);});
  ASSERT_NE(view.get(), nullptr);
  const auto & text = view.get()->data;
  EXPECT_TRUE(contains(text, "2 sensors")) << text;
  EXPECT_TRUE(contains(text, "with 5 points in frame [front]")) << text;
  EXPECT_TRUE(contains(text, "with 2 points in frame [back]")) << text;
}

TEST_F(StringViewsTest, TheTopicsOfWhatWasTheNavState)
{
  crom::Component plain("system_node", "/", Parameters().arguments());
  const auto topics = easynav::StringViews(plain, false).topics();
  for (const std::string topic : {"odometry/filtered", "goals", "plan", "map",
      "global_costmap/costmap_raw", "navigation_state", "cmd_vel", "cmd_vel_controller",
      "cmd_vel_takeover", "cmd_vel_override", "perceptions/points"})
  {
    EXPECT_NE(std::find(topics.begin(), topics.end(), topic), topics.end()) << topic;
  }
  for (const auto & topic : topics) {
    EXPECT_NE(topic.front(), '/') << topic << ": relative, in the namespace of EasyNav";
  }
  crom::Component stamped("other_system", "/", Parameters().arguments());
  const auto with_stamp = easynav::StringViews(stamped, true).topics();
  EXPECT_NE(std::find(with_stamp.begin(), with_stamp.end(), "cmd_vel_stamped"), with_stamp.end());
  EXPECT_EQ(std::find(with_stamp.begin(), with_stamp.end(), "cmd_vel"), with_stamp.end());
}

TEST_F(StringViewsTest, EachGroupOfSensorsHasItsView)
{
  crom::Component system("system_node", "/robot1", Parameters().arguments());
  easynav::StringViews views(system, false, {"perceptions/front", "perceptions/points"});
  const auto topics = views.topics();
  EXPECT_NE(std::find(topics.begin(), topics.end(), "perceptions/front"), topics.end());
  EXPECT_NE(std::find(topics.begin(), topics.end(), "perceptions/points"), topics.end());

  crom::Component lasers("lasers", "/robot1", Parameters().arguments());
  auto front = lasers.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    "perceptions/front", crom::Options::with_capacity(1024 * 1024));
  auto other = lasers.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    "perceptions/points", crom::Options::with_capacity(1024 * 1024));
  auto cloud = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(7, 1));
  cloud.header.frame_id = "front_laser";
  front.set(cloud);
  cloud = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(3, 1));
  cloud.header.frame_id = "camera";
  other.set(cloud);

  auto front_view = lasers.connect_in<crom::std_msgs::msg::String>(
    "/robot1/perceptions/front/stringview");
  auto points_view = lasers.connect_in<crom::std_msgs::msg::String>(
    "/robot1/perceptions/points/stringview");
  easynav::testing::in_cycles(system, [&](crom::Cycle & c) {views.update(c);});
  ASSERT_NE(front_view.get(), nullptr);
  ASSERT_NE(points_view.get(), nullptr);
  // Each view says only the sensors of its group.
  EXPECT_TRUE(contains(front_view.get()->data, "1 sensors")) << front_view.get()->data;
  EXPECT_TRUE(contains(front_view.get()->data, "with 7 points in frame [front_laser]"));
  EXPECT_FALSE(contains(front_view.get()->data, "camera"));
  EXPECT_TRUE(contains(points_view.get()->data, "with 3 points in frame [camera]"));
  EXPECT_FALSE(contains(points_view.get()->data, "front_laser"));
}

TEST_F(StringViewsTest, WhatTheControllerCommandsBeforeAnybodyElseHasItsSay)
{
  crom::Component system("system_node", "/", Parameters().arguments());
  easynav::StringViews views(system, false);
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto command = controller.connect_out<crom::geometry_msgs::msg::TwistStamped>(
    "cmd_vel_controller");
  auto view = controller.connect_in<crom::std_msgs::msg::String>("/cmd_vel_controller/stringview");
  crom::geometry_msgs::msg::TwistStamped twist;
  twist.header.stamp = easynav::to_stamp(crom::Time::from_nanoseconds(2'500'000'000));
  twist.twist.linear.x = 0.25;
  twist.twist.angular.z = -0.5;
  command.set(twist);
  easynav::testing::in_cycles(system, [&](crom::Cycle & c) {views.update(c);});
  ASSERT_NE(view.get(), nullptr);
  EXPECT_EQ(view.get()->data, "{ 2.500 } Twist with (0.25, 0, 0) (0, 0, -0.5)");
}

TEST_F(StringViewsTest, TextThatDoesNotChangeIsNotWrittenAgain)
{
  crom::Component system("system_node", "/", Parameters().arguments());
  easynav::StringViews views(system, false);
  crom::Component lasers("lasers", "/", Parameters().arguments());
  auto front = lasers.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    "/perceptions/points", crom::Options::with_capacity(1024 * 1024));
  front.set(easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(5, 1)));
  auto view = lasers.connect_in<crom::std_msgs::msg::String>("/perceptions/points/stringview");
  easynav::testing::in_cycles(system, [&](crom::Cycle & c) {views.update(c);});
  ASSERT_NE(view.get(), nullptr);
  // The same sensors with the same points: the text of the view is the same.
  easynav::testing::in_cycles(system, [&](crom::Cycle & c) {views.update(c);});
  EXPECT_FALSE(view.updated());
}
