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

#ifndef EASYNAV_COMMON__TRANSFORMS_HPP_
#define EASYNAV_COMMON__TRANSFORMS_HPP_

#include <cmath>

#include "Eigen/Geometry"

#include "crom/crom.hpp"

#include "crom/geometry_msgs/msg/pose.hpp"
#include "crom/geometry_msgs/msg/quaternion.hpp"
#include "crom/geometry_msgs/msg/transform.hpp"

namespace easynav
{

/// Rigid transforms as each party has them: crom::Transform where frames are asked and
/// told (crom::Tf), Eigen where the mathematics is done, messages where they travel.

/// @brief A transform, for doing mathematics with it.
inline Eigen::Isometry3d to_eigen(const crom::Transform & transform)
{
  const auto & t = transform.translation;
  const auto & r = transform.rotation;  // x, y, z, w
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = Eigen::Quaterniond(r[3], r[0], r[1], r[2]).normalized().toRotationMatrix();
  out.translation() = Eigen::Vector3d(t[0], t[1], t[2]);
  return out;
}

/// @brief A transform, for telling it or composing it with what crom::Tf gives.
inline crom::Transform to_transform(const Eigen::Isometry3d & transform)
{
  const Eigen::Quaterniond q(transform.rotation());
  const auto & t = transform.translation();
  crom::Transform out;
  out.translation = {t.x(), t.y(), t.z()};
  out.rotation = {q.x(), q.y(), q.z(), q.w()};
  return out;
}

inline crom::Transform to_transform(const crom::geometry_msgs::msg::Transform & message)
{
  crom::Transform out;
  out.translation = {message.translation.x, message.translation.y, message.translation.z};
  out.rotation = {message.rotation.x, message.rotation.y, message.rotation.z, message.rotation.w};
  return out;
}

/// @brief Where a pose is, as the transform that takes its frame to the frame it is said in.
inline crom::Transform to_transform(const crom::geometry_msgs::msg::Pose & pose)
{
  crom::Transform out;
  out.translation = {pose.position.x, pose.position.y, pose.position.z};
  out.rotation = {
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w};
  return out;
}

inline crom::geometry_msgs::msg::Transform to_transform_msg(const crom::Transform & transform)
{
  crom::geometry_msgs::msg::Transform message;
  message.translation.x = transform.translation[0];
  message.translation.y = transform.translation[1];
  message.translation.z = transform.translation[2];
  message.rotation.x = transform.rotation[0];
  message.rotation.y = transform.rotation[1];
  message.rotation.z = transform.rotation[2];
  message.rotation.w = transform.rotation[3];
  return message;
}

inline crom::geometry_msgs::msg::Pose to_pose_msg(const crom::Transform & transform)
{
  crom::geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation[0];
  pose.position.y = transform.translation[1];
  pose.position.z = transform.translation[2];
  pose.orientation.x = transform.rotation[0];
  pose.orientation.y = transform.rotation[1];
  pose.orientation.z = transform.rotation[2];
  pose.orientation.w = transform.rotation[3];
  return pose;
}

inline Eigen::Isometry3d to_eigen(const crom::geometry_msgs::msg::Pose & pose)
{
  return to_eigen(to_transform(pose));
}

inline crom::geometry_msgs::msg::Pose to_pose_msg(const Eigen::Isometry3d & transform)
{
  return to_pose_msg(to_transform(transform));
}

/// @brief The rotation about z of an orientation.
inline double get_yaw(const crom::geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

/// @brief The orientation that is a rotation of `yaw` about z.
inline crom::geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  crom::geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

/// @brief Roll, pitch and yaw of a rotation (about x, y and z, applied in the order z, y, x).
inline Eigen::Vector3d get_rpy(const Eigen::Matrix3d & rotation)
{
  const double pitch = std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));
  // At the poles roll and yaw are one rotation: all of it goes to yaw
  if (std::abs(rotation(2, 0)) > 1.0 - 1e-12) {
    return {0.0, pitch, std::atan2(-rotation(0, 1), rotation(1, 1))};
  }
  return {std::atan2(rotation(2, 1), rotation(2, 2)), pitch,
    std::atan2(rotation(1, 0), rotation(0, 0))};
}

/// @brief The rotation with that roll, pitch and yaw.
inline Eigen::Quaterniond quaternion_from_rpy(double roll, double pitch, double yaw)
{
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

/// @brief The planar transform at (x, y) rotated `yaw` about z.
inline Eigen::Isometry3d isometry_from_xy_yaw(double x, double y, double yaw)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  out.translation() = Eigen::Vector3d(x, y, 0.0);
  return out;
}

}  // namespace easynav

#endif  // EASYNAV_COMMON__TRANSFORMS_HPP_
