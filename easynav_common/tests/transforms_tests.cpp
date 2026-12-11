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

#include <cmath>

#include "gtest/gtest.h"

#include "easynav_common/Transforms.hpp"

namespace
{
const double kPi = std::acos(-1.0);

void expect_same(const crom::Transform & a, const crom::Transform & b)
{
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(a.translation[i], b.translation[i], 1e-12) << i;
  }
  // q and -q are the same rotation.
  double dot = 0.0;
  for (int i = 0; i < 4; ++i) {
    dot += a.rotation[i] * b.rotation[i];
  }
  EXPECT_NEAR(std::abs(dot), 1.0, 1e-12);
}
}  // namespace

TEST(TransformsTest, EigenAndCromAgree)
{
  const auto planar = crom::Transform::from_xy_yaw(1.0, -2.0, kPi / 3.0);
  const Eigen::Isometry3d eigen = easynav::to_eigen(planar);
  EXPECT_NEAR(eigen.translation().x(), 1.0, 1e-12);
  EXPECT_NEAR(eigen.translation().y(), -2.0, 1e-12);
  expect_same(easynav::to_transform(eigen), planar);

  // Composition, inverse and moving a point give the same either way.
  const auto other = crom::Transform::from_xy_yaw(0.5, 0.25, -kPi / 2.0);
  expect_same(easynav::to_transform(eigen * easynav::to_eigen(other)), planar.then(other));
  expect_same(easynav::to_transform(eigen.inverse()), planar.inverse());
  const auto moved = planar.apply({0.3, 0.4, 0.5});
  const Eigen::Vector3d point = eigen * Eigen::Vector3d(0.3, 0.4, 0.5);
  EXPECT_NEAR(moved[0], point.x(), 1e-12);
  EXPECT_NEAR(moved[1], point.y(), 1e-12);
  EXPECT_NEAR(moved[2], point.z(), 1e-12);
  expect_same(easynav::to_transform(easynav::isometry_from_xy_yaw(1.0, -2.0, kPi / 3.0)), planar);
}

TEST(TransformsTest, MessagesAndBack)
{
  const Eigen::Isometry3d eigen =
    Eigen::Translation3d(1.0, 2.0, 3.0) * easynav::quaternion_from_rpy(0.1, -0.2, 0.3);
  const auto transform = easynav::to_transform(eigen);
  expect_same(easynav::to_transform(easynav::to_transform_msg(transform)), transform);
  expect_same(easynav::to_transform(easynav::to_pose_msg(transform)), transform);
  const auto pose = easynav::to_pose_msg(eigen);
  EXPECT_DOUBLE_EQ(pose.position.z, 3.0);
  EXPECT_TRUE(easynav::to_eigen(pose).isApprox(eigen, 1e-12));
  // A message that was never filled is the identity, not a rotation that is none.
  EXPECT_TRUE(easynav::to_eigen(crom::geometry_msgs::msg::Pose()).isApprox(
    Eigen::Isometry3d::Identity()));
}

TEST(TransformsTest, YawOfAnOrientation)
{
  for (const double yaw : {0.0, 0.5, -0.5, kPi / 2.0, -kPi / 2.0, 3.0, -3.0, kPi}) {
    const auto q = easynav::quaternion_from_yaw(yaw);
    EXPECT_NEAR(std::remainder(easynav::get_yaw(q) - yaw, 2.0 * kPi), 0.0, 1e-12) << yaw;
    EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-12) << yaw;
    EXPECT_NEAR(crom::Transform::from_xy_yaw(0.0, 0.0, yaw).yaw(), easynav::get_yaw(q),
      1e-9) << yaw;
  }
  EXPECT_DOUBLE_EQ(easynav::get_yaw(crom::geometry_msgs::msg::Quaternion()), 0.0);
}

TEST(TransformsTest, RollPitchYaw)
{
  for (const double roll : {0.0, 0.3, -1.2}) {
    for (const double pitch : {0.0, 0.4, -1.0}) {
      for (const double yaw : {0.0, 2.5, -2.5}) {
        const auto rpy = easynav::get_rpy(
          easynav::quaternion_from_rpy(roll, pitch, yaw).toRotationMatrix());
        EXPECT_NEAR(rpy.x(), roll, 1e-9) << roll << " " << pitch << " " << yaw;
        EXPECT_NEAR(rpy.y(), pitch, 1e-9) << roll << " " << pitch << " " << yaw;
        EXPECT_NEAR(rpy.z(), yaw, 1e-9) << roll << " " << pitch << " " << yaw;
      }
    }
  }
  // Looking straight up or down, roll and yaw are one rotation: it stays a rotation.
  for (const double pitch : {kPi / 2.0, -kPi / 2.0}) {
    const Eigen::Matrix3d rotation = easynav::quaternion_from_rpy(0.3, pitch,
      0.7).toRotationMatrix();
    const auto rpy = easynav::get_rpy(rotation);
    EXPECT_NEAR(rpy.y(), pitch, 1e-6);
    EXPECT_TRUE(
      easynav::quaternion_from_rpy(rpy.x(), rpy.y(), rpy.z()).toRotationMatrix().isApprox(rotation,
      1e-6));
  }
}
