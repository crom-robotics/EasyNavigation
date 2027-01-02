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


#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using namespace std::chrono_literals;

namespace
{

/// A component of its own, in a domain of its own, and its transforms.
struct TfTestContext
{
  explicit TfTestContext(const std::string & name = "tf_test_node")
  : component(name, "/", easynav::testing::Parameters().arguments()),
    tf(component.tf())
  {
  }

  easynav::testing::Domain domain;
  crom::Component component;
  crom::Tf tf;
};

}  // namespace

class PerceptionsOpsTest : public ::testing::Test
{
};


TEST(PerceptionsOpsViewTests, FilterTest)
{
  easynav::PointPerceptions perceptions;

  {
    auto perception = std::make_shared<easynav::PointPerception>();

    perception->valid = true;
    for (float i = -1.0f; i <= 1.0f; i += 0.1f) {
      pcl::PointXYZ pt;
      pt.x = i;
      pt.y = i;
      pt.z = i;
      perception->data.push_back(pt);
    }

    perceptions.push_back(perception);
  }

  easynav::PointPerceptionsOpsView view(perceptions);

  std::vector<double> min_bounds = {0.0, 0.0, 0.0};
  std::vector<double> max_bounds = {0.5, 0.5, 0.5};
  view.filter(min_bounds, max_bounds);

  pcl::PointCloud<pcl::PointXYZ> result = view.as_points();
  for (const auto & pt : result.points) {
    EXPECT_GE(pt.x, 0.0f);
    EXPECT_LE(pt.x, 0.5f);
    EXPECT_GE(pt.y, 0.0f);
    EXPECT_LE(pt.y, 0.5f);
    EXPECT_GE(pt.z, 0.0f);
    EXPECT_LE(pt.z, 0.5f);
  }
}


TEST_F(PerceptionsOpsTest, CollapseTest)
{
  easynav::PointPerceptions perceptions;

  auto perception = std::make_shared<easynav::PointPerception>();

  perception->valid = true;
  perception->data.push_back(pcl::PointXYZ(1.0f, 2.0f, 0.9f));
  perception->data.push_back(pcl::PointXYZ(1.0f, 4.0f, 1.3f));

  perceptions.push_back(perception);

  pcl::PointCloud<pcl::PointXYZ> collapsed =
    easynav::PointPerceptionsOpsView(perceptions)
    .collapse({NAN, NAN, 0.5})
    .as_points();

  EXPECT_EQ(collapsed.size(), 2u);
  for (const auto & pt : collapsed.points) {
    EXPECT_FLOAT_EQ(pt.x, 1.0f);
    EXPECT_FLOAT_EQ(pt.z, 0.5f);
  }

  EXPECT_EQ(perception->data.size(), 2u);
  EXPECT_FLOAT_EQ(perception->data[0].x, 1.0f);
  EXPECT_FLOAT_EQ(perception->data[0].y, 2.0f);
  EXPECT_FLOAT_EQ(perception->data[0].z, 0.9f);
  EXPECT_FLOAT_EQ(perception->data[1].x, 1.0f);
  EXPECT_FLOAT_EQ(perception->data[1].y, 4.0f);
  EXPECT_FLOAT_EQ(perception->data[1].z, 1.3f);
}

TEST(PerceptionsOpsViewTests, DownsampleTest)
{
  easynav::PointPerceptions perceptions;

  {
    auto perception = std::make_shared<easynav::PointPerception>();

    perception->valid = true;
    for (float i = 0.0; i < 1.0; i += 0.1f) {
      pcl::PointXYZ pt;
      pt.x = i;
      pt.y = 0.0f;
      pt.z = 0.0f;
      perception->data.push_back(pt);
    }
    perceptions.push_back(perception);
  }

  easynav::PointPerceptionsOpsView view(perceptions);
  view.downsample(0.2);

  pcl::PointCloud<pcl::PointXYZ> result = view.as_points();
  EXPECT_LE(result.size(), 6u);
}


/// brief Fuse test (basic TF transform with identity)
TEST_F(PerceptionsOpsTest, FuseOperation)
{
  TfTestContext tf_ctx;
  auto & tf = tf_ctx.tf;

  const crom::Time stamp = tf_ctx.component.now();

  ASSERT_TRUE(
    tf.set(
      "odom", "sensor", stamp,
      crom::Transform::from_translation(1.0, 0.0, 0.0)));
  ASSERT_TRUE(
    tf.set(
      "odom", "sensor2", stamp,
      crom::Transform::from_translation(-1.0, 0.0, 0.0)));

  easynav::PointPerceptions perceptions;

  {
    auto perception = std::make_shared<easynav::PointPerception>();

    perception->valid = true;
    perception->stamp = stamp;
    perception->frame_id = "sensor";
    perception->data.push_back(pcl::PointXYZ(1.0, 2.0, 3.0));

    perceptions.push_back(perception);
  }

  {
    auto perception = std::make_shared<easynav::PointPerception>();

    perception->valid = true;
    perception->stamp = stamp;
    perception->frame_id = "sensor2";
    perception->data.push_back(pcl::PointXYZ(1.0, 2.0, 3.0));

    perceptions.push_back(perception);
  }

  pcl::PointCloud<pcl::PointXYZ> fused =
    easynav::PointPerceptionsOpsView(perceptions)
    .fuse(tf, "odom")
    .as_points();

  ASSERT_EQ(fused.size(), 2u);

  EXPECT_FLOAT_EQ(fused[0].x, 2.0f);  // sensor +1.0
  EXPECT_FLOAT_EQ(fused[0].y, 2.0f);
  EXPECT_FLOAT_EQ(fused[0].z, 3.0f);

  EXPECT_FLOAT_EQ(fused[1].x, 0.0f);  // sensor2 -1.0
  EXPECT_FLOAT_EQ(fused[1].y, 2.0f);
  EXPECT_FLOAT_EQ(fused[1].z, 3.0f);
}


TEST(PerceptionsOpsViewCtor, FromSinglePerception_Basic)
{
  easynav::PointPerception p;
  p.valid = true;
  p.frame_id = "sensor";
  p.stamp = crom::Time::from_nanoseconds(123'000'000'456);

  // Populate a simple cloud of test points
  for (int i = -5; i <= 5; ++i) {
    p.data.emplace_back(static_cast<float>(i) * 0.1f, 1.0f, 2.0f);
  }

  easynav::PointPerceptionsOpsView view(p);
  pcl::PointCloud<pcl::PointXYZ> out = view.as_points();

  ASSERT_EQ(out.size(), p.data.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    EXPECT_FLOAT_EQ(out[i].x, p.data[i].x);
    EXPECT_FLOAT_EQ(out[i].y, p.data[i].y);
    EXPECT_FLOAT_EQ(out[i].z, p.data[i].z);
  }
}

TEST(PerceptionsOpsViewCtor, FromSinglePerception_EmptyOrInvalid)
{
  // Empty but valid
  {
    easynav::PointPerception p;
    p.valid = true;
    easynav::PointPerceptionsOpsView view(p);
    EXPECT_EQ(view.as_points().size(), 0u);
  }

  // With data but invalid
  {
    easynav::PointPerception p;
    p.valid = false;
    p.data.emplace_back(1.f, 2.f, 3.f);
    easynav::PointPerceptionsOpsView view(p);
    EXPECT_EQ(view.as_points().size(), 0u);
  }
}

TEST(PerceptionsOpsViewCtor, FromSinglePerception_FilterDownsampleCollapse)
{
  easynav::PointPerception p;
  p.valid = true;

  // Fill with a 3x3x3 grid of points
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      for (int z = -1; z <= 1; ++z) {
        p.data.emplace_back(
          static_cast<float>(x),
          static_cast<float>(y),
          static_cast<float>(z));
      }
    }
  }

  easynav::PointPerceptionsOpsView view(p);

  // Filter: keep points within [0, 1]
  view.filter({0.0, 0.0, 0.0}, {1.0, 1.0, 1.0});
  auto filtered = view.as_points();
  ASSERT_EQ(filtered.size(), 8u);

  // Downsample: coarse resolution, should not increase count
  view.downsample(1.0);
  auto down = view.as_points();
  EXPECT_LE(down.size(), 8u);

  // Collapse: force Z = 0.25
  auto collapsed = easynav::PointPerceptionsOpsView(p)
    .filter({0.0, 0.0, 0.0}, {1.0, 1.0, 1.0})
    .collapse({NAN, NAN, 0.25})
    .as_points();
  ASSERT_EQ(collapsed.size(), 8u);
  for (const auto & pt : collapsed.points) {
    EXPECT_FLOAT_EQ(pt.z, 0.25f);
  }
}

TEST(PerceptionsOpsViewCtor, FromOneOfManyPerceptions_UseOneAndOperate)
{
  easynav::PointPerceptions many;

  auto selected = std::make_shared<easynav::PointPerception>();
  selected->valid = true;
  selected->frame_id = "sensor1";
  selected->stamp = crom::Time::from_nanoseconds(2'000'000'000);
  selected->data.clear();
  selected->data.emplace_back(0.f, 0.f, 0.f);
  selected->data.emplace_back(0.5f, 0.5f, 0.5f);
  selected->data.emplace_back(1.0f, 1.0f, 1.0f);
  many.push_back(selected);

  easynav::PointPerceptionsOpsView view(*selected);

  // Must contain the same data
  auto pts = view.as_points();
  ASSERT_EQ(pts.size(), selected->data.size());
  for (std::size_t i = 0; i < pts.size(); ++i) {
    EXPECT_FLOAT_EQ(pts[i].x, selected->data[i].x);
  }

  // Apply filter
  view.filter({0.25, 0.25, 0.25}, {0.75, 0.75, 0.75});
  pts = view.as_points();
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_FLOAT_EQ(pts[0].x, 0.5f);

  // Collapse test
  auto collapsed = easynav::PointPerceptionsOpsView(*selected)
    .filter({0.25, 0.25, 0.25}, {0.75, 0.75, 0.75})
    .collapse({NAN, NAN, 0.1})
    .as_points();
  ASSERT_EQ(collapsed.size(), 1u);
  EXPECT_FLOAT_EQ(collapsed[0].z, 0.1f);
}

TEST_F(PerceptionsOpsTest, FromSinglePerception_AddAndFuseWithTF)
{
  TfTestContext tf_ctx;
  auto & tf = tf_ctx.tf;

  const crom::Time stamp = tf_ctx.component.now();

  easynav::PointPerception base;
  base.valid = true;
  base.frame_id = "sensorA";
  base.stamp = stamp;
  base.data.emplace_back(1.f, 2.f, 3.f);

  easynav::PointPerceptionsOpsView view(base);

  // Add a second perception
  pcl::PointCloud<pcl::PointXYZ> other;
  other.emplace_back(10.f, 20.f, 30.f);
  auto & view2 = view.add(other, "sensorB", stamp);

  // Register TFs

  ASSERT_TRUE(
    tf.set(
      "odom", "base_link", stamp,
      crom::Transform::from_translation(0.0, 0.0, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "base_link", "sensorA", stamp,
      crom::Transform::from_translation(1.0, 0.0, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "base_link", "sensorB", stamp,
      crom::Transform::from_translation(-2.0, 0.0, 0.0)));

  // Fuse to "odom" and check both transformed points
  auto fused_pts = view2.fuse(tf, "odom").as_points();
  ASSERT_EQ(fused_pts.size(), 2u);
  EXPECT_FLOAT_EQ(fused_pts[0].x, 2.0f);
  EXPECT_FLOAT_EQ(fused_pts[1].x, 8.0f);
}

TEST_F(PerceptionsOpsTest, FromSinglePerception_AddAndFuseWithTFDense)
{
  TfTestContext tf_ctx;
  auto & tf = tf_ctx.tf;

  const crom::Time stamp = tf_ctx.component.now();

  easynav::PointPerception base;
  base.valid = true;
  base.frame_id = "sensorA";
  base.stamp = stamp;
  base.data.emplace_back(1.f, 2.f, 3.f);

  easynav::PointPerceptionsOpsView view(base);

  // Add a second perception
  pcl::PointCloud<pcl::PointXYZ> other;
  other.emplace_back(10.f, 20.f, 30.f);

  // Add a third perception
  pcl::PointCloud<pcl::PointXYZ> dense_cloud;
  dense_cloud.reserve(250000);
  const int rings = 128;
  const int points_per_ring = 2000;
  for (int r = 0; r < rings; r++) {
    float elev = -15.0f + 30.0f * (static_cast<float>(r) / static_cast<float>(rings));
    float elev_rad = elev * M_PI / 180.0f;

    for (int i = 0; i < points_per_ring; i++) {
      float azim = static_cast<float>(i) * 0.18f;
      float azim_rad = azim * M_PI / 180.0f;

      float dist = 10.0f + 5.0f * std::sin(i * 0.002f);

      dense_cloud.emplace_back(
        dist * std::cos(elev_rad) * std::cos(azim_rad),
        dist * std::cos(elev_rad) * std::sin(azim_rad),
        dist * std::sin(elev_rad));
    }
  }

  // Add a fourth perception
  pcl::PointCloud<pcl::PointXYZ> dense_cloud_2;
  dense_cloud_2.reserve(250000);
  for (int r = 0; r < rings; r++) {
    float elev = -15.0f + 30.0f * (static_cast<float>(r) / static_cast<float>(rings));
    float elev_rad = elev * M_PI / 180.0f;

    for (int i = 0; i < points_per_ring; i++) {
      float azim = static_cast<float>(i) * 0.18f;
      float azim_rad = azim * M_PI / 180.0f;

      float dist = 10.0f + 5.0f * std::sin(i * 0.002f);

      dense_cloud_2.emplace_back(
        dist * std::cos(elev_rad) * std::cos(azim_rad),
        dist * std::cos(elev_rad) * std::sin(azim_rad),
        dist * std::sin(elev_rad));
    }
  }

  view.add(other, "sensorB", stamp)
  .add(dense_cloud, "sensorC", stamp)
  .add(dense_cloud_2, "sensorD", stamp);

  // Register TFs
  ASSERT_TRUE(
    tf.set(
      "odom", "sensorA", stamp,
      crom::Transform::from_translation(1.0, 0.0, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "odom", "sensorB", stamp,
      crom::Transform::from_translation(-2.0, 0.0, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "odom", "sensorC", stamp,
      crom::Transform::from_translation(0.0, 1.5, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "odom", "sensorD", stamp,
      crom::Transform::from_translation(0.0, -1.0, 0.0)));

  // Fuse to "odom" and check both transformed points
  auto t_start = std::chrono::steady_clock::now();
  auto fused_pts = view.fuse(tf, "odom").as_points();
  auto t_end = std::chrono::steady_clock::now();

  double ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start).count();

  tf_ctx.component.info(
    "Fuse() executed in %.2f ms with ~%zu points",
    ms, fused_pts.size());

  ASSERT_EQ(fused_pts.size(), dense_cloud.size() + dense_cloud_2.size() + 2);

  EXPECT_FLOAT_EQ(fused_pts[0].x, 2.0f);  // 1 + 1
  EXPECT_FLOAT_EQ(fused_pts[1].x, 8.0f);  // 10 - 2
}

TEST_F(PerceptionsOpsTest, CollapseDenseLidarPerformance)
{
  TfTestContext tf_ctx("test_collapse_dense_lidar");

  easynav::PointPerceptions perceptions;
  auto perception = std::make_shared<easynav::PointPerception>();

  perception->valid = true;
  perception->frame_id = "sensor_lidar";
  perception->stamp = tf_ctx.component.now();

  pcl::PointCloud<pcl::PointXYZ> dense_cloud;
  dense_cloud.reserve(250000);

  const int rings = 128;
  const int points_per_ring = 2000;
  for (int r = 0; r < rings; ++r) {
    float elev_deg = -15.0f + 30.0f * (static_cast<float>(r) / static_cast<float>(rings));
    float elev_rad = elev_deg * static_cast<float>(M_PI) / 180.0f;

    for (int i = 0; i < points_per_ring; ++i) {
      float azim_deg = static_cast<float>(i) * 0.18f;
      float azim_rad = azim_deg * static_cast<float>(M_PI) / 180.0f;

      float dist = 10.0f + 5.0f * std::sin(static_cast<float>(i) * 0.002f);

      dense_cloud.emplace_back(
        dist * std::cos(elev_rad) * std::cos(azim_rad),
        dist * std::cos(elev_rad) * std::sin(azim_rad),
        dist * std::sin(elev_rad));
    }
  }

  perception->data = dense_cloud;
  perceptions.push_back(perception);

  auto t_start = std::chrono::steady_clock::now();
  pcl::PointCloud<pcl::PointXYZ> collapsed =
    easynav::PointPerceptionsOpsView(perceptions)
    .collapse({NAN, NAN, 0.5})
    .as_points();
  auto t_end = std::chrono::steady_clock::now();

  double ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start).count();

  tf_ctx.component.info(
    "Collapse() executed in %.2f ms with %zu input points and %zu output points",
    ms,
    dense_cloud.size(),
    static_cast<std::size_t>(collapsed.size()));

  EXPECT_EQ(collapsed.size(), dense_cloud.size());

  ASSERT_FALSE(collapsed.empty());

  const auto & src0 = dense_cloud.points[0];
  const auto & dst0 = collapsed.points[0];
  EXPECT_FLOAT_EQ(dst0.x, src0.x);
  EXPECT_FLOAT_EQ(dst0.y, src0.y);
  EXPECT_FLOAT_EQ(dst0.z, 0.5f);

  const std::size_t mid_idx = collapsed.size() / 2;
  const auto & src_mid = dense_cloud.points[mid_idx];
  const auto & dst_mid = collapsed.points[mid_idx];
  EXPECT_FLOAT_EQ(dst_mid.x, src_mid.x);
  EXPECT_FLOAT_EQ(dst_mid.y, src_mid.y);
  EXPECT_FLOAT_EQ(dst_mid.z, 0.5f);

  const std::size_t last_idx = collapsed.size() - 1;
  const auto & src_last = dense_cloud.points[last_idx];
  const auto & dst_last = collapsed.points[last_idx];
  EXPECT_FLOAT_EQ(dst_last.x, src_last.x);
  EXPECT_FLOAT_EQ(dst_last.y, src_last.y);
  EXPECT_FLOAT_EQ(dst_last.z, 0.5f);

  EXPECT_EQ(perception->data.size(), dense_cloud.size());
  EXPECT_FLOAT_EQ(perception->data[0].x, dense_cloud[0].x);
  EXPECT_FLOAT_EQ(perception->data[0].y, dense_cloud[0].y);
  EXPECT_FLOAT_EQ(perception->data[0].z, dense_cloud[0].z);
}


TEST_F(PerceptionsOpsTest, All_pipeline)
{
  TfTestContext tf_ctx;
  auto & tf = tf_ctx.tf;

  const crom::Time stamp = tf_ctx.component.now();

  easynav::PointPerception base;
  base.valid = true;
  base.frame_id = "sensorA";
  base.stamp = stamp;
  base.data.emplace_back(1.f, 2.f, 3.f);

  easynav::PointPerceptionsOpsView view(base);

  // Add a second perception
  pcl::PointCloud<pcl::PointXYZ> other;
  other.emplace_back(10.f, 20.f, 30.f);

  // Add a third perception
  pcl::PointCloud<pcl::PointXYZ> dense_cloud;
  dense_cloud.reserve(250000);
  const int rings = 128;
  const int points_per_ring = 2000;
  for (int r = 0; r < rings; r++) {
    float elev = -15.0f + 30.0f * (static_cast<float>(r) / static_cast<float>(rings));
    float elev_rad = elev * M_PI / 180.0f;

    for (int i = 0; i < points_per_ring; i++) {
      float azim = static_cast<float>(i) * 0.18f;
      float azim_rad = azim * M_PI / 180.0f;

      float dist = 10.0f + 5.0f * std::sin(i * 0.002f);

      dense_cloud.emplace_back(
        dist * std::cos(elev_rad) * std::cos(azim_rad),
        dist * std::cos(elev_rad) * std::sin(azim_rad),
        dist * std::sin(elev_rad));
    }
  }

  // Add a fourth perception
  pcl::PointCloud<pcl::PointXYZ> dense_cloud_2;
  dense_cloud_2.reserve(250000);
  for (int r = 0; r < rings; r++) {
    float elev = -15.0f + 30.0f * (static_cast<float>(r) / static_cast<float>(rings));
    float elev_rad = elev * M_PI / 180.0f;

    for (int i = 0; i < points_per_ring; i++) {
      float azim = static_cast<float>(i) * 0.18f;
      float azim_rad = azim * M_PI / 180.0f;

      float dist = 10.0f + 5.0f * std::sin(i * 0.002f);

      dense_cloud_2.emplace_back(
        dist * std::cos(elev_rad) * std::cos(azim_rad),
        dist * std::cos(elev_rad) * std::sin(azim_rad),
        dist * std::sin(elev_rad));
    }
  }

  view.add(other, "sensorB", stamp)
  .add(dense_cloud, "sensorC", stamp)
  .add(dense_cloud_2, "sensorD", stamp);

  // Register TFs
  ASSERT_TRUE(
    tf.set(
      "odom", "sensorA", stamp,
      crom::Transform::from_translation(1.0, 0.0, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "odom", "sensorB", stamp,
      crom::Transform::from_translation(-2.0, 0.0, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "odom", "sensorC", stamp,
      crom::Transform::from_translation(0.0, 1.5, 0.0)));

  ASSERT_TRUE(
    tf.set(
      "odom", "sensorD", stamp,
      crom::Transform::from_translation(0.0, -1.0, 0.0)));

  // Fuse to "odom" and check both transformed points
  auto t_start = std::chrono::steady_clock::now();
  auto fused_pts = view
    .downsample(0.1)
    .filter({NAN, NAN, 1.0}, {NAN, NAN, 2.0})
    .fuse(tf, "odom")
    .filter({0.0, NAN, NAN}, {NAN, NAN, NAN})
    .collapse({NAN, NAN, 1.0})
    .as_points();
  auto t_end = std::chrono::steady_clock::now();

  double ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start).count();

  tf_ctx.component.info(
    "All pipeline executed in %.2f ms with ~%zu points",
    ms, fused_pts.size());
}

TEST(PerceptionsOpsViewTests, CollapseEager_OwningView_ModifiesOwnedData)
{
  easynav::PointPerception p;
  p.valid = true;
  p.frame_id = "sensor";
  p.stamp = crom::Time();
  p.data.emplace_back(1.0f, 2.0f, 0.9f);
  p.data.emplace_back(1.0f, 4.0f, 1.3f);

  easynav::PointPerceptionsOpsView view(p);

  view.collapse({NAN, NAN, 0.5}, /*lazy=*/ false);

  auto collapsed = view.as_points();
  ASSERT_EQ(collapsed.size(), 2u);
  EXPECT_FLOAT_EQ(collapsed[0].x, 1.0f);
  EXPECT_FLOAT_EQ(collapsed[0].z, 0.5f);
  EXPECT_FLOAT_EQ(collapsed[1].x, 1.0f);
  EXPECT_FLOAT_EQ(collapsed[1].z, 0.5f);

  const auto & owned_perceptions = view.get_perceptions();
  ASSERT_EQ(owned_perceptions.size(), 1u);
  ASSERT_TRUE(owned_perceptions[0]);
  EXPECT_FLOAT_EQ(owned_perceptions[0]->data[0].z, 0.5f);
  EXPECT_FLOAT_EQ(owned_perceptions[0]->data[1].z, 0.5f);

  EXPECT_FLOAT_EQ(p.data[0].z, 0.9f);
  EXPECT_FLOAT_EQ(p.data[1].z, 1.3f);
}

TEST(PerceptionsOpsViewTests, CollapseEager_NonOwningView_Ignored)
{
  easynav::PointPerceptions perceptions;
  auto perception = std::make_shared<easynav::PointPerception>();

  perception->valid = true;
  perception->frame_id = "sensor";
  perception->stamp = crom::Time();
  perception->data.emplace_back(1.0f, 2.0f, 0.9f);
  perception->data.emplace_back(1.0f, 4.0f, 1.3f);
  perceptions.push_back(perception);

  easynav::PointPerceptionsOpsView view(perceptions);

  view.collapse({NAN, NAN, 0.5}, /*lazy=*/ false);

  auto out = view.as_points();
  ASSERT_EQ(out.size(), 2u);
  EXPECT_FLOAT_EQ(out[0].z, 0.9f);
  EXPECT_FLOAT_EQ(out[1].z, 1.3f);

  EXPECT_FLOAT_EQ(perception->data[0].z, 0.9f);
  EXPECT_FLOAT_EQ(perception->data[1].z, 1.3f);
}

// fuse(): the transform at the stamp of each perception, never the latest; a stamp slightly
// ahead of the latest TF is extrapolated by crom::Tf.
class FuseExactTimeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // ext_odom -> ext_sensor moving along x at 1 m/s, 50 Hz, from t0 to t0 + 1 s.
    for (int i = 0; i <= 50; ++i) {
      ASSERT_TRUE(
        tf_.set(
          "ext_odom", "ext_sensor", at(i * 0.02),
          crom::Transform::from_translation(i * 0.02, 0.0, 0.0)));
    }
  }

  crom::Time at(double offset) const
  {
    return crom::Time() + crom::Duration::from_seconds(t0_ + offset);
  }

  easynav::PointPerception perception_at(double offset) const
  {
    easynav::PointPerception p;
    p.valid = true;
    p.frame_id = "ext_sensor";
    p.stamp = at(offset);
    p.data.emplace_back(0.0f, 0.0f, 0.0f);
    return p;
  }

  TfTestContext tf_ctx_;
  crom::Tf & tf_ {tf_ctx_.tf};
  const double t0_ {500.0};
};

TEST_F(FuseExactTimeTest, DefaultMaxIs50ms)
{
  // crom::Tf has no getter for it: what a lookup does tells.
  const auto inside = tf_.at("ext_odom", "ext_sensor", at(1.0) + 50ms);
  ASSERT_TRUE(inside.has_value());
  EXPECT_TRUE(inside->extrapolated);
  EXPECT_NEAR(inside->transform.translation[0], 1.05, 1e-6);
  EXPECT_FALSE(tf_.at("ext_odom", "ext_sensor", at(1.0) + 50'000'001ns).has_value());
}

TEST_F(FuseExactTimeTest, InsideHistoryUsesExactTime)
{
  auto p = perception_at(0.51);
  easynav::PointPerceptionsOpsView view(p);
  crom::Time stamp;
  view.fuse(tf_, "ext_odom", stamp);
  const auto cloud = view.as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 0.51, 1e-5);
  EXPECT_EQ(stamp, at(0.51));
}

TEST_F(FuseExactTimeTest, SlightlyAheadIsExtrapolated)
{
  for (double ahead : {0.001, 0.01, 0.03, 0.05}) {
    SCOPED_TRACE(ahead);
    auto p = perception_at(1.0 + ahead);
    easynav::PointPerceptionsOpsView view(p);
    crom::Time stamp;
    view.fuse(tf_, "ext_odom", stamp);
    const auto cloud = view.as_points();
    ASSERT_EQ(cloud.size(), 1u);
    EXPECT_NEAR(cloud[0].x, 1.0 + ahead, 1e-5);  // Not the stale 1.0.
    EXPECT_EQ(stamp, at(1.0 + ahead));
  }
}

TEST_F(FuseExactTimeTest, StampAheadOfWhatIsKnownIsNeverPlacedWithTheLatest)
{
  // Half a second ahead of the latest transform: left out, not placed where the latest says.
  auto p = perception_at(1.5);
  easynav::PointPerceptionsOpsView view(p);
  crom::Time stamp;
  view.fuse(tf_, "ext_odom", stamp);
  EXPECT_TRUE(view.as_points().empty());
  EXPECT_FALSE(view.all_placed());
  EXPECT_EQ(stamp, crom::Time());
}

TEST_F(FuseExactTimeTest, OldStampUsesItsTransformAlthoughLaterOnesExist)
{
  for (double offset : {0.0, 0.02, 0.25, 0.99, 1.0}) {
    SCOPED_TRACE(offset);
    auto p = perception_at(offset);
    easynav::PointPerceptionsOpsView view(p);
    crom::Time stamp;
    const auto cloud = view.fuse(tf_, "ext_odom", stamp).as_points();
    ASSERT_EQ(cloud.size(), 1u);
    EXPECT_NEAR(cloud[0].x, offset, 1e-5);  // Not 1.0, the latest.
    EXPECT_EQ(stamp, at(offset));
    EXPECT_TRUE(view.all_placed());
  }
}

TEST_F(FuseExactTimeTest, StampOutIsOnlyRaised)
{
  auto p = perception_at(0.5);
  easynav::PointPerceptionsOpsView view(p);
  crom::Time stamp = at(0.9);
  view.fuse(tf_, "ext_odom", stamp);
  EXPECT_EQ(stamp, at(0.9));
  stamp = at(0.1);
  view.fuse(tf_, "ext_odom", stamp);
  EXPECT_EQ(stamp, at(0.5));
}

// A perception whose transform fails in fuse() is left out: its points are not in the target
// frame (before, they came out untransformed, in the sensor frame).
class FuseWithoutTfTest : public FuseExactTimeTest
{
protected:
  easynav::PointPerception in_frame(const std::string & frame, double offset, float x) const
  {
    auto p = perception_at(offset);
    p.frame_id = frame;
    p.data.clear();
    p.data.emplace_back(x, 0.0f, 0.0f);
    return p;
  }
};

TEST_F(FuseWithoutTfTest, UnknownFrameIsLeftOut)
{
  auto p = in_frame("ext_ghost", 0.5, 0.3f);
  easynav::PointPerceptionsOpsView view(p);
  view.fuse(tf_, "ext_odom");
  EXPECT_TRUE(view.as_points().empty());
}

TEST_F(FuseWithoutTfTest, MixedKeepsOnlyTransformed)
{
  auto ok = std::make_shared<easynav::PointPerception>(in_frame("ext_sensor", 0.5, 0.0f));
  auto ghost = std::make_shared<easynav::PointPerception>(in_frame("ext_ghost", 0.5, 7.0f));
  easynav::PointPerceptions perceptions {ok, ghost};
  easynav::PointPerceptionsOpsView view(perceptions);
  const auto cloud = view.fuse(tf_, "ext_odom").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 0.5, 1e-5);  // ext_sensor's TF at its stamp: x = 0.5
  EXPECT_FALSE(view.all_placed());
}

TEST_F(FuseWithoutTfTest, AlreadyInTargetFrameKeptAsIs)
{
  auto in_target = std::make_shared<easynav::PointPerception>(in_frame("ext_odom", 0.5, 2.5f));
  auto ghost = std::make_shared<easynav::PointPerception>(in_frame("ext_ghost", 0.5, 7.0f));
  easynav::PointPerceptions perceptions {in_target, ghost};
  easynav::PointPerceptionsOpsView view(perceptions);
  const auto cloud = view.fuse(tf_, "ext_odom").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_FLOAT_EQ(cloud[0].x, 2.5f);
}

TEST_F(FuseWithoutTfTest, EagerFilterLeavesItOut)
{
  auto p = in_frame("ext_ghost", 0.5, 0.3f);
  easynav::PointPerceptionsOpsView view(p);
  view.fuse(tf_, "ext_odom").filter({-10.0, NAN, NAN}, {10.0, NAN, NAN}, false);
  EXPECT_TRUE(view.as_points().empty());
}

TEST_F(FuseWithoutTfTest, LazyFilterLeavesItOut)
{
  auto p = in_frame("ext_ghost", 0.5, 0.3f);
  easynav::PointPerceptionsOpsView view(p);
  view.fuse(tf_, "ext_odom").filter({-10.0, NAN, NAN}, {10.0, NAN, NAN});
  EXPECT_TRUE(view.as_points().empty());
}

TEST_F(FuseWithoutTfTest, DoubleFuseLikeNavMapObstacleFilter)
{
  // fuse(robot) -> filter in robot frame -> fuse(map): the ghost never reaches the map.
  auto ok = std::make_shared<easynav::PointPerception>(in_frame("ext_sensor", 0.5, 0.2f));
  auto ghost = std::make_shared<easynav::PointPerception>(in_frame("ext_ghost", 0.5, 0.2f));
  easynav::PointPerceptions perceptions {ok, ghost};
  easynav::PointPerceptionsOpsView view(perceptions);
  const auto cloud = view.fuse(tf_, "ext_sensor")
    .filter({-3.0, -3.0, NAN}, {3.0, 3.0, 1.2}, false)
    .fuse(tf_, "ext_odom")
    .as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 0.7, 1e-5);  // 0.2 in the sensor, which was at 0.5 at the stamp
}

TEST_F(FuseWithoutTfTest, LaterFuseRecovers)
{
  auto p = in_frame("ext_late", 0.5, 0.3f);
  easynav::PointPerceptionsOpsView view(p);
  EXPECT_TRUE(view.fuse(tf_, "ext_odom").as_points().empty());
  EXPECT_FALSE(view.all_placed());

  ASSERT_TRUE(
    tf_.set_static("ext_odom", "ext_late", crom::Transform::from_translation(2.0, 0.0, 0.0)));

  const auto cloud = view.fuse(tf_, "ext_odom").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 2.3, 1e-5);
  EXPECT_TRUE(view.all_placed());
}

TEST_F(FuseWithoutTfTest, TooFarAheadIsLeftOut)
{
  // Beyond the 50 ms extrapolation the exact-time lookup fails.
  for (double ahead : {0.06, 0.2, 5.0}) {
    SCOPED_TRACE(ahead);
    auto p = perception_at(1.0 + ahead);
    easynav::PointPerceptionsOpsView view(p);
    view.fuse(tf_, "ext_odom");
    EXPECT_TRUE(view.as_points().empty());
    EXPECT_FALSE(view.all_placed());
  }
}

TEST_F(FuseWithoutTfTest, MixedAheadKeepsOnlyUsable)
{
  auto ok = std::make_shared<easynav::PointPerception>(perception_at(1.02));
  auto late = std::make_shared<easynav::PointPerception>(perception_at(1.5));
  easynav::PointPerceptions perceptions {ok, late};
  easynav::PointPerceptionsOpsView view(perceptions);
  crom::Time stamp;
  const auto cloud = view.fuse(tf_, "ext_odom", stamp).as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 1.02, 1e-5);
  EXPECT_EQ(stamp, at(1.02));
}

TEST_F(FuseWithoutTfTest, AddAfterFuseKeepsItsPoints)
{
  // add() after fuse(): the new points are taken as they are, as before.
  auto p = in_frame("ext_ghost", 0.5, 0.3f);
  easynav::PointPerceptionsOpsView view(p);
  view.fuse(tf_, "ext_odom");
  pcl::PointCloud<pcl::PointXYZ> extra;
  extra.push_back(pcl::PointXYZ(4.0f, 0.0f, 0.0f));
  view.add(extra, "ext_odom", at(0.5));
  const auto cloud = view.as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_FLOAT_EQ(cloud[0].x, 4.0f);
}

// The robot moves between the stamp of the points and the instant they are used at.
class FuseMovingRobotTest : public ::testing::Test
{
protected:
  static constexpr double kMount = 0.2;  // mv_base -> mv_sensor, along x.

  void SetUp() override
  {
    // mv_odom -> mv_base, 50 Hz: 1 m/s along x for a second, then a quarter turn in another.
    for (int i = 0; i <= 100; ++i) {
      const double t = i * 0.02;
      const double x = std::min(t, 1.0);
      const double yaw = t > 1.0 ? (t - 1.0) * M_PI / 2.0 : 0.0;
      ASSERT_TRUE(tf_.set("mv_odom", "mv_base", at(t), crom::Transform::from_xy_yaw(x, 0.0, yaw)));
    }
    ASSERT_TRUE(
      tf_.set_static("mv_base", "mv_sensor", crom::Transform::from_translation(kMount, 0, 0)));
  }

  crom::Time at(double offset) const
  {
    return crom::Time() + crom::Duration::from_seconds(t0_ + offset);
  }

  // What mv_sensor sees at `offset` (in the first second) of the point (x, y) of mv_odom.
  std::shared_ptr<easynav::PointPerception> seen_at(double offset, double x, double y) const
  {
    auto p = std::make_shared<easynav::PointPerception>();
    p->valid = true;
    p->frame_id = "mv_sensor";
    p->stamp = at(offset);
    p->data.emplace_back(
      static_cast<float>(x - offset - kMount), static_cast<float>(y), 0.0f);
    return p;
  }

  TfTestContext tf_ctx_;
  crom::Tf & tf_ {tf_ctx_.tf};
  const double t0_ {800.0};
};

TEST_F(FuseMovingRobotTest, FuseUsesTheTransformOfTheStamp)
{
  // The robot went on and turned since: the point is where it was seen, not elsewhere.
  for (double offset : {0.0, 0.2, 0.5, 1.0}) {
    SCOPED_TRACE(offset);
    easynav::PointPerceptions perceptions {seen_at(offset, 3.0, 0.5)};
    easynav::PointPerceptionsOpsView view(perceptions);
    crom::Time stamp;
    const auto cloud = view.fuse(tf_, "mv_odom", stamp).as_points();
    ASSERT_EQ(cloud.size(), 1u);
    EXPECT_NEAR(cloud[0].x, 3.0, 1e-5);
    EXPECT_NEAR(cloud[0].y, 0.5, 1e-5);
    EXPECT_EQ(stamp, at(offset));
    EXPECT_TRUE(view.all_placed());
  }
}

TEST_F(FuseMovingRobotTest, FuseToTheRobotIsWhereItWasThen)
{
  easynav::PointPerceptions perceptions {seen_at(0.2, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view(perceptions);
  const auto cloud = view.fuse(tf_, "mv_base").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 2.8, 1e-5);  // As seen: fuse() does not move it.
}

TEST_F(FuseMovingRobotTest, FuseAtFollowsTheRobotAsItAdvances)
{
  // Seen once, 2.8 m ahead: it gets closer as the robot goes on, with no new cloud.
  easynav::PointPerceptions perceptions {seen_at(0.2, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view;
  for (double when : {0.2, 0.3, 0.5, 0.8, 1.0}) {
    SCOPED_TRACE(when);
    pcl::PointCloud<pcl::PointXYZ> cloud;
    view.look_at(perceptions).fuse_at(tf_, "mv_base", at(when), "mv_odom").as_points(cloud);
    ASSERT_EQ(cloud.size(), 1u);
    EXPECT_NEAR(cloud[0].x, 3.0 - when, 1e-5);
    EXPECT_NEAR(cloud[0].y, 0.0, 1e-5);
    EXPECT_TRUE(view.all_placed());
  }
}

TEST_F(FuseMovingRobotTest, FuseAtAnEarlierInstantToo)
{
  easynav::PointPerceptions perceptions {seen_at(0.8, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view(perceptions);
  const auto cloud = view.fuse_at(tf_, "mv_base", at(0.1), "mv_odom").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 2.9, 1e-5);
}

TEST_F(FuseMovingRobotTest, FuseAtFollowsTheRobotAsItTurns)
{
  // The robot is at (1, 0); the point, 2 m ahead of it before it turns.
  easynav::PointPerceptions perceptions {seen_at(0.5, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view;
  for (double when : {1.0, 1.5, 2.0}) {
    SCOPED_TRACE(when);
    const double yaw = (when - 1.0) * M_PI / 2.0;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    view.look_at(perceptions).fuse_at(tf_, "mv_base", at(when), "mv_odom").as_points(cloud);
    ASSERT_EQ(cloud.size(), 1u);
    EXPECT_NEAR(cloud[0].x, 2.0 * std::cos(yaw), 1e-5);
    EXPECT_NEAR(cloud[0].y, -2.0 * std::sin(yaw), 1e-5);
  }
}

TEST_F(FuseMovingRobotTest, FuseAtMovesWhatIsAlreadyInTheTargetFrame)
{
  auto in_base = std::make_shared<easynav::PointPerception>();
  in_base->valid = true;
  in_base->frame_id = "mv_base";
  in_base->stamp = at(0.2);
  in_base->data.emplace_back(2.8f, 0.0f, 0.0f);
  easynav::PointPerceptions perceptions {in_base};
  easynav::PointPerceptionsOpsView view(perceptions);
  crom::Time stamp;
  auto cloud = view.fuse_at(tf_, "mv_base", at(0.8), "mv_odom", stamp).as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 2.2, 1e-5);
  EXPECT_EQ(stamp, at(0.2));
  // At its own stamp it is where it was; and fuse() leaves it as it is.
  cloud = view.fuse_at(tf_, "mv_base", at(0.2), "mv_odom").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 2.8, 1e-5);
  cloud = view.fuse(tf_, "mv_base").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_FLOAT_EQ(cloud[0].x, 2.8f);
}

TEST_F(FuseMovingRobotTest, FuseAtToTheFixedFrameIsFuse)
{
  // The fixed frame does not move: the instant asked changes nothing, even one never told.
  auto in_odom = std::make_shared<easynav::PointPerception>();
  in_odom->valid = true;
  in_odom->frame_id = "mv_odom";
  in_odom->stamp = at(0.2);
  in_odom->data.emplace_back(7.0f, 1.0f, 0.0f);
  easynav::PointPerceptions perceptions {seen_at(0.2, 3.0, 0.0), in_odom};
  easynav::PointPerceptionsOpsView view(perceptions);
  const auto cloud = view.fuse_at(tf_, "mv_odom", at(50.0), "mv_odom").as_points();
  ASSERT_EQ(cloud.size(), 2u);
  EXPECT_NEAR(cloud[0].x, 3.0, 1e-5);
  EXPECT_FLOAT_EQ(cloud[1].x, 7.0f);
  EXPECT_FLOAT_EQ(cloud[1].y, 1.0f);
  EXPECT_TRUE(view.all_placed());
}

TEST_F(FuseMovingRobotTest, EachPerceptionUsesItsOwnStamp)
{
  // Two sensors saw the same point at different instants: it is one point.
  auto early = seen_at(0.2, 3.0, 0.4);
  auto late = seen_at(0.6, 3.0, 0.4);
  easynav::PointPerceptions perceptions {early, late};
  easynav::PointPerceptionsOpsView view(perceptions);
  crom::Time stamp;
  auto cloud = view.fuse(tf_, "mv_odom", stamp).as_points();
  ASSERT_EQ(cloud.size(), 2u);
  for (const auto & p : cloud) {
    EXPECT_NEAR(p.x, 3.0, 1e-5);
    EXPECT_NEAR(p.y, 0.4, 1e-5);
  }
  EXPECT_EQ(stamp, at(0.6));

  crom::Time stamp_at;
  cloud = view.fuse_at(tf_, "mv_base", at(0.8), "mv_odom", stamp_at).as_points();
  ASSERT_EQ(cloud.size(), 2u);
  for (const auto & p : cloud) {
    EXPECT_NEAR(p.x, 2.2, 1e-5);
    EXPECT_NEAR(p.y, 0.4, 1e-5);
  }
  EXPECT_EQ(stamp_at, at(0.6));

  // As seen, each from where the robot was: 2.8 and 2.4 ahead.
  cloud = view.fuse(tf_, "mv_base").as_points();
  ASSERT_EQ(cloud.size(), 2u);
  EXPECT_NEAR(cloud[0].x, 2.8, 1e-5);
  EXPECT_NEAR(cloud[1].x, 2.4, 1e-5);
}

TEST_F(FuseMovingRobotTest, NoTransformAtTheStampIsLeftOut)
{
  // Before the first transform told: nothing says where the robot was.
  auto too_old = seen_at(-1.0, 3.0, 0.0);
  auto good = seen_at(0.4, 3.0, 0.0);
  easynav::PointPerceptions perceptions {too_old, good};
  easynav::PointPerceptionsOpsView view(perceptions);

  crom::Time stamp;
  auto cloud = view.fuse(tf_, "mv_odom", stamp).as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 3.0, 1e-5);
  EXPECT_FALSE(view.all_placed());
  EXPECT_EQ(stamp, at(0.4));  // Only of what was placed.

  cloud = view.fuse_at(tf_, "mv_base", at(0.8), "mv_odom").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 2.2, 1e-5);
  EXPECT_FALSE(view.all_placed());

  // Filters leave it out too, lazy and eager.
  cloud = view.filter({-10.0, NAN, NAN}, {10.0, NAN, NAN}).as_points();
  EXPECT_EQ(cloud.size(), 1u);
  cloud = view.filter({-10.0, NAN, NAN}, {10.0, NAN, NAN}, false).as_points();
  EXPECT_EQ(cloud.size(), 1u);
}

TEST_F(FuseMovingRobotTest, NoTransformAtTheInstantAskedLeavesAllOut)
{
  easynav::PointPerceptions perceptions {seen_at(0.2, 3.0, 0.0), seen_at(0.6, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view(perceptions);
  // Further ahead of the odometry than crom::Tf goes on, and before it started.
  for (double when : {2.2, 7.0, -0.5}) {
    SCOPED_TRACE(when);
    crom::Time stamp;
    EXPECT_TRUE(view.fuse_at(tf_, "mv_base", at(when), "mv_odom", stamp).as_points().empty());
    EXPECT_FALSE(view.all_placed());
    EXPECT_EQ(stamp, crom::Time());
  }
  // A fixed frame nobody told.
  EXPECT_TRUE(view.fuse_at(tf_, "mv_base", at(0.8), "mv_nowhere").as_points().empty());
  EXPECT_FALSE(view.all_placed());
  // And then one that is known: all back.
  EXPECT_EQ(view.fuse_at(tf_, "mv_base", at(0.8), "mv_odom").as_points().size(), 2u);
  EXPECT_TRUE(view.all_placed());
}

TEST_F(FuseMovingRobotTest, SlightlyAheadOfTheOdometryIsExtrapolated)
{
  // 40 ms after the last transform, turning at 90 deg/s: 3.6 deg more.
  easynav::PointPerceptions perceptions {seen_at(0.5, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view(perceptions);
  const auto cloud = view.fuse_at(tf_, "mv_base", at(2.04), "mv_odom").as_points();
  ASSERT_EQ(cloud.size(), 1u);
  const double yaw = 1.04 * M_PI / 2.0;
  EXPECT_NEAR(cloud[0].x, 2.0 * std::cos(yaw), 1e-4);
  EXPECT_NEAR(cloud[0].y, -2.0 * std::sin(yaw), 1e-4);
  EXPECT_TRUE(view.all_placed());
}

TEST_F(FuseMovingRobotTest, AllPlacedOnlyCountsValidPerceptionsWithPoints)
{
  auto invalid = seen_at(-1.0, 3.0, 0.0);
  invalid->valid = false;
  auto empty = seen_at(-1.0, 3.0, 0.0);
  empty->data.clear();
  easynav::PointPerceptions perceptions {invalid, nullptr, empty, seen_at(0.2, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view(perceptions);
  EXPECT_TRUE(view.all_placed());  // Nothing fused yet.
  EXPECT_EQ(view.fuse_at(tf_, "mv_base", at(0.8), "mv_odom").as_points().size(), 1u);
  EXPECT_TRUE(view.all_placed());
  EXPECT_EQ(view.fuse(tf_, "mv_odom").as_points().size(), 1u);
  EXPECT_TRUE(view.all_placed());
}

TEST_F(FuseMovingRobotTest, LookAtForgetsWhatWasNotPlaced)
{
  easynav::PointPerceptions bad {seen_at(-1.0, 3.0, 0.0)};
  easynav::PointPerceptions good {seen_at(0.2, 3.0, 0.0)};
  easynav::PointPerceptionsOpsView view;
  view.look_at(bad).fuse_at(tf_, "mv_base", at(0.8), "mv_odom");
  EXPECT_FALSE(view.all_placed());
  view.look_at(good);
  EXPECT_TRUE(view.all_placed());
  view.fuse_at(tf_, "mv_base", at(0.8), "mv_odom");
  EXPECT_TRUE(view.all_placed());
  view.look_at(bad).fuse(tf_, "mv_odom");
  EXPECT_FALSE(view.all_placed());
}

TEST_F(FuseMovingRobotTest, FiltersWorkWhereTheRobotIsAtTheInstantAsked)
{
  // A box 2.5 m ahead of the robot: the point, 2.8 m ahead when seen, enters it as it goes on.
  easynav::PointPerceptions perceptions {seen_at(0.2, 3.0, 0.0)};
  for (bool lazy : {true, false}) {
    SCOPED_TRACE(lazy);
    easynav::PointPerceptionsOpsView view;
    view.look_at(perceptions).fuse_at(tf_, "mv_base", at(0.4), "mv_odom")
    .filter({NAN, NAN, NAN}, {2.5, NAN, NAN}, lazy);
    EXPECT_TRUE(view.as_points().empty());
    view.look_at(perceptions).fuse_at(tf_, "mv_base", at(0.6), "mv_odom")
    .filter({NAN, NAN, NAN}, {2.5, NAN, NAN}, lazy);
    EXPECT_EQ(view.as_points().size(), 1u);
  }
}

TEST_F(FuseMovingRobotTest, StampZeroMeansTheLatestOfTheTransforms)
{
  // A perception with no stamp has no instant: crom::Tf answers with the latest it has.
  auto unstamped = seen_at(0.0, 3.0, 0.0);
  unstamped->stamp = crom::Time();
  easynav::PointPerceptions perceptions {unstamped};
  easynav::PointPerceptionsOpsView view(perceptions);
  crom::Time stamp;
  const auto cloud = view.fuse(tf_, "mv_base", stamp).as_points();
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 3.0, 1e-5);  // 2.8 in the sensor, 0.2 ahead of the robot.
  EXPECT_EQ(stamp, crom::Time());
}

TEST_F(PerceptionsOpsTest, FilterPostFuse_Lazy_AppliesInTargetFrame)
{
  TfTestContext tf_ctx;
  auto & tf = tf_ctx.tf;

  const crom::Time stamp = tf_ctx.component.now();

  // TF: odom -> sensor (x + 1.0)
  ASSERT_TRUE(
    tf.set(
      "odom", "sensor", stamp,
      crom::Transform::from_translation(1.0, 0.0, 0.0)));

  easynav::PointPerception p;
  p.valid = true;
  p.frame_id = "sensor";
  p.stamp = stamp;
  // In "sensor"
  p.data.emplace_back(0.0f, 0.0f, 0.0f);     // in odom -> (1, 0, 0)
  p.data.emplace_back(-0.75f, 0.0f, 0.0f);   // in odom -> (0.25, 0, 0)

  easynav::PointPerceptionsOpsView view(p);

  // fuse + lazy filter in odom: x >= 0.5
  auto cloud = view
    .fuse(tf, "odom")
    .filter({0.5, NAN, NAN}, {NAN, NAN, NAN})  // lazy_post_fuse by default = true
    .as_points();

  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_FLOAT_EQ(cloud[0].x, 1.0f);  // onlsy the first point will survice (x=1 in odom)
}

TEST_F(PerceptionsOpsTest, FilterPostFuse_Eager_AppliesInTargetFrame)
{
  TfTestContext tf_ctx;
  auto & tf = tf_ctx.tf;

  const crom::Time stamp = tf_ctx.component.now();

  // TF: odom -> sensor (x + 1.0)
  ASSERT_TRUE(
    tf.set(
      "odom", "sensor", stamp,
      crom::Transform::from_translation(1.0, 0.0, 0.0)));

  easynav::PointPerception p;
  p.valid = true;
  p.frame_id = "sensor";
  p.stamp = stamp;
  p.data.emplace_back(0.0f, 0.0f, 0.0f);     // -> (1, 0, 0) in odom
  p.data.emplace_back(-0.75f, 0.0f, 0.0f);   // -> (0.25, 0, 0) un odom

  easynav::PointPerceptionsOpsView view(p);

  auto cloud = view
    .fuse(tf, "odom")
    .filter({0.5, NAN, NAN}, {NAN, NAN, NAN}, /*lazy_post_fuse=*/ false)
    .as_points();

  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_FLOAT_EQ(cloud[0].x, 1.0f);
}

TEST_F(PerceptionsOpsTest, Filter_PreAndPostFuse_EagerCombination)
{
  TfTestContext tf_ctx;
  auto & tf = tf_ctx.tf;

  const crom::Time stamp = tf_ctx.component.now();

  // TF: odom -> sensor (x + 1.0)
  ASSERT_TRUE(
    tf.set(
      "odom", "sensor", stamp,
      crom::Transform::from_translation(1.0, 0.0, 0.0)));

  easynav::PointPerception p;
  p.valid = true;
  p.frame_id = "sensor";
  p.stamp = stamp;
  p.data.emplace_back(-1.0f, 0.0f, 0.0f);  // will disrcard in pre-fuse filter
  p.data.emplace_back(0.0f, 0.0f, 0.0f);   // -> (1,0,0) in odom
  p.data.emplace_back(1.0f, 0.0f, 0.0f);   // -> (2,0,0) in odom

  easynav::PointPerceptionsOpsView view(p);

  auto cloud = view
    // pre-fuse filter in frame "sensor": x in [0, 1]
    .filter({0.0, NAN, NAN}, {1.0, NAN, NAN})
    // Fuse to "odom"
    .fuse(tf, "odom")
    // post-fuse eager filter: x >= 1.5 in odom
    .filter({1.5, NAN, NAN}, {NAN, NAN, NAN}, /*lazy_post_fuse=*/ false)
    .as_points();

  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_FLOAT_EQ(cloud[0].x, 2.0f);  // only the original point x=1 in sensor survives
}

TEST(PerceptionsOpsViewTests, CollapseLazy_DoesNotAffectIntermediateFilter)
{
  easynav::PointPerception p;
  p.valid = true;
  p.frame_id = "sensor";
  p.stamp = crom::Time();
  p.data.emplace_back(1.0f, 2.0f, 0.9f);
  p.data.emplace_back(1.0f, 4.0f, 1.3f);

  easynav::PointPerceptionsOpsView view(p);

  // Collapse lazy Z=1.0
  view.collapse({NAN, NAN, 1.0}, /*lazy=*/ true);

  // Filter in z [1.0, 1.0] in sensor frame: applied to original z (0.9 and 1.3),
  // so both points are discarded.
  view.filter({NAN, NAN, 1.0}, {NAN, NAN, 1.0});

  auto cloud = view.as_points();
  EXPECT_EQ(cloud.size(), 0u);
}

// ─────────────────────────────────────────────────────────────────────────────
// Empty input tests — nothing must throw or crash when the view has no data
// ─────────────────────────────────────────────────────────────────────────────

TEST(PerceptionsOpsViewEmpty, EmptyVectorAsPoints)
{
  easynav::PointPerceptions empty;
  easynav::PointPerceptionsOpsView view(empty);

  auto cloud = view.as_points();
  EXPECT_EQ(cloud.size(), 0u);
}

TEST(PerceptionsOpsViewEmpty, EmptyVectorDownsample)
{
  easynav::PointPerceptions empty;
  easynav::PointPerceptionsOpsView view(empty);

  view.downsample(0.1);
  auto cloud = view.as_points();
  EXPECT_EQ(cloud.size(), 0u);
}

TEST(PerceptionsOpsViewEmpty, EmptyVectorFilter)
{
  easynav::PointPerceptions empty;
  easynav::PointPerceptionsOpsView view(empty);

  view.filter({-1.0, -1.0, NAN}, {1.0, 1.0, NAN});
  auto cloud = view.as_points();
  EXPECT_EQ(cloud.size(), 0u);
}

TEST(PerceptionsOpsViewEmpty, EmptyVectorCollapse)
{
  easynav::PointPerceptions empty;
  easynav::PointPerceptionsOpsView view(empty);

  view.collapse({NAN, NAN, 0.0});
  auto cloud = view.as_points();
  EXPECT_EQ(cloud.size(), 0u);
}

TEST(PerceptionsOpsViewEmpty, EmptyVectorFullPipeline)
{
  // Mirrors the pattern used by SerestController::closest_obstacle_distance
  easynav::PointPerceptions empty;
  easynav::PointPerceptionsOpsView view(empty);

  view.downsample(0.3)
  .filter({-5.0, -5.0, NAN}, {5.0, 5.0, 2.0})
  .collapse({NAN, NAN, 0.1})
  .downsample(0.3);

  auto cloud = view.as_points();
  EXPECT_EQ(cloud.size(), 0u);
}

TEST(PerceptionsOpsViewEmpty, EmptyVectorGetPerceptions)
{
  easynav::PointPerceptions empty;
  easynav::PointPerceptionsOpsView view(empty);

  const auto & percs = view.get_perceptions();
  EXPECT_TRUE(percs.empty());
}

TEST(PerceptionsOpsViewEmpty, NullptrEntriesInVector)
{
  // A vector with nullptrs should not crash — handled by the !pptr guard
  easynav::PointPerceptions perceptions;
  perceptions.push_back(nullptr);
  perceptions.push_back(nullptr);

  easynav::PointPerceptionsOpsView view(perceptions);
  auto cloud = view.as_points();
  EXPECT_EQ(cloud.size(), 0u);
}
