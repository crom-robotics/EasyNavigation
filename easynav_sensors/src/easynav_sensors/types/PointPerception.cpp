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
#include <cstdio>
#include <cstring>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

#include "crom/sensor_msgs/msg/laser_scan.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"
#include "crom/sensor_msgs/msg/point_field.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{

using namespace std::chrono_literals;

void PointPerceptionHandler::on_initialize()
{
  // Create the perception data instance
  perception_data_ = std::make_shared<PointPerception>();

  const std::string topic = parameter("topic", "");
  const std::string msg_type = parameter("type", "");
  if (topic.empty()) {
    throw std::runtime_error("Sensor [" + get_sensor_name() + "] has no 'topic'");
  }

  // The inputs are read in the real-time cycle: nothing happens when a message arrives.
  if (msg_type == "sensor_msgs/msg/PointCloud2") {
    const auto capacity = parameter("capacity", static_cast<std::int64_t>(kCloudCapacity));
    if (capacity <= 0) {
      throw std::runtime_error(
              "Sensor [" + get_sensor_name() + "]: 'capacity' must be more than zero");
    }
    cloud_in_ =
      get_component().connect_in<crom::sensor_msgs::msg::PointCloud2>(
        topic, crom::Options::with_capacity(static_cast<std::size_t>(capacity)).as_fixed());
  } else if (msg_type == "sensor_msgs/msg/LaserScan") {
    scan_in_ = get_component().connect_in<crom::sensor_msgs::msg::LaserScan>(topic);
  } else {
    throw std::runtime_error(
            "Unsupported message type for PointPerceptionHandler [" + msg_type + "]");
  }
  tf_.emplace(get_component().tf(kRealTimeCycle));
  crop_robot_ = parameter("crop_robot", false);
  crop_margin_ = parameter("crop_margin", 0.05);
  if (!std::isfinite(crop_margin_) || crop_margin_ < 0.0) {
    throw std::runtime_error(
            "Sensor [" + get_sensor_name() + "]: 'crop_margin' must be finite and >= 0");
  }
  if (crop_robot_) {
    geometry_ = get_robot_geometry(get_component());
  }
  declare<PointPerception>(get_sensor_name());
}

void PointPerceptionHandler::add_inputs(crom::Inputs & inputs)
{
  // The one it opened, of a cloud or of a scan.
  if (cloud_in_) {
    inputs.add(cloud_in_);
  }
  if (scan_in_) {
    inputs.add(scan_in_);
  }
}

bool PointPerceptionHandler::cycle_rt(
  [[maybe_unused]] crom::Cycle & cycle)
{
  // What arrived since the last cycle, if anything: the latest one.
  bool arrived = false;
  crom::Time stamp;
  try {
    if (scan_in_ && scan_in_.updated()) {
      if (const auto * msg = scan_in_.get()) {
        convert(*msg, cloud_);
        frame_ = msg->header.frame_id;
        stamp = to_time(msg->header.stamp);
        arrived = true;
      }
    } else if (cloud_in_ && cloud_in_.updated()) {
      if (const auto * msg = cloud_in_.get()) {
        convert(*msg, cloud_);
        frame_ = msg->header.frame_id;
        stamp = to_time(msg->header.stamp);
        arrived = true;
      }
    }
  } catch (const std::exception & e) {
    // A message that cannot be read is not a perception; the last good one stays.
    static crom::Throttle rarely(2s);
    if (rarely()) {
      get_component().warn(
        "Sensor [%s]: a message could not be read: %s", get_sensor_name().c_str(), e.what());
    }
  }
  if (arrived && crop_robot_) {
    crop_robot(stamp);
  }
  if (arrived) {
    perception_data_->set_pending_cloud(std::move(cloud_), std::move(frame_), stamp);
  }
  // Also without a new message: one that waited for its transform may have it now.
  perception_data_->integrate_pending_perceptions(*tf_);
  // New for who uses it: a message that waits for its transform is not, yet.
  return perception_data_->consume_new_data();
}

void PointPerceptionHandler::crop_robot(crom::Time stamp)
{
  // Where the robot was when the sensor saw the points: the transform at their stamp
  const auto found = tf_->at(get_tf_info().robot_footprint_frame, frame_, stamp);
  if (!found) {
    static crom::Throttle rarely(2s);
    if (rarely()) {
      get_component().warn(
        "Sensor [%s]: the robot cannot be cropped, no transform from [%s] to the robot: %s",
        get_sensor_name().c_str(), frame_.c_str(), tf_->why().c_str());
    }
    return;
  }
  const Eigen::Isometry3d to_robot = to_eigen(found->transform);
  const double top = geometry_.height + crop_margin_;
  const auto & footprint = geometry_.footprint;
  const bool polygon = footprint.size() >= 3;
  const double reach = geometry_.radius + crop_margin_;
  for (auto & p : cloud_.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    const Eigen::Vector3d q = to_robot * Eigen::Vector3d(p.x, p.y, p.z);
    if (q.z() > top) {
      continue;
    }
    const bool on_robot = polygon ?
      footprint_contains(footprint, q.x(), q.y()) ||
      footprint_border_distance(footprint, q.x(), q.y()) <= crop_margin_ :
      std::hypot(q.x(), q.y()) <= reach;
    if (on_robot) {
      p.x = p.y = p.z = std::numeric_limits<float>::quiet_NaN();
    }
  }
}

void PointPerceptionHandler::set_perception(NavState & nav_state, bool usable)
{
  // By value: the NavState keeps the room of the cloud from one cycle to the next.
  const bool valid = perception_data_->valid;
  perception_data_->valid = valid && usable;
  nav_state.set(get_sensor_name(), *perception_data_);
  perception_data_->valid = valid;
}

void
convert(const crom::sensor_msgs::msg::LaserScan & scan, pcl::PointCloud<pcl::PointXYZ> & pc)
{
  const size_t num_points = scan.ranges.size();

  if (pc.points.size() != num_points) {
    pc.points.resize(num_points);
  }

  pc.header.frame_id = scan.header.frame_id;
  pc.width = static_cast<uint32_t>(pc.points.size());
  pc.height = 1;
  pc.is_dense = false;

  for (size_t i = 0; i < num_points; ++i) {
    float range = scan.ranges[i];

    pcl::PointXYZ & point = pc.points[i];

    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
      point.x = std::numeric_limits<float>::quiet_NaN();
      point.y = std::numeric_limits<float>::quiet_NaN();
      point.z = std::numeric_limits<float>::quiet_NaN();
    } else {
      float angle = scan.angle_min + i * scan.angle_increment;
      point.x = range * std::cos(angle);
      point.y = range * std::sin(angle);
      point.z = 0.0f;
    }
  }
}

void
convert(const crom::sensor_msgs::msg::PointCloud2 & msg, pcl::PointCloud<pcl::PointXYZ> & pc)
{
  using crom::sensor_msgs::msg::PointField;
  const std::size_t count = static_cast<std::size_t>(msg.width) * msg.height;
  pc.header.frame_id = msg.header.frame_id;
  pc.is_dense = msg.is_dense;
  pc.points.clear();
  pc.width = 0;
  pc.height = 1;
  // An empty cloud (nothing seen) is a valid perception.
  if (count == 0 || msg.data.empty()) {
    return;
  }

  // Where x, y and z are in each point.
  std::optional<std::size_t> offsets[3];
  for (const auto & field : msg.fields) {
    for (int axis = 0; axis < 3; ++axis) {
      if (field.name == std::string(1, static_cast<char>('x' + axis))) {
        if (field.datatype != PointField::FLOAT32) {
          throw std::runtime_error("field '" + field.name + "' of the cloud is not a float32");
        }
        offsets[axis] = field.offset;
      }
    }
  }
  if (!offsets[0] || !offsets[1] || !offsets[2]) {
    throw std::runtime_error("the cloud has no x, y and z fields");
  }
  const std::uint64_t step = msg.point_step;
  for (const auto & offset : offsets) {
    if (*offset + sizeof(float) > step) {
      throw std::runtime_error("a field of the cloud is outside its points");
    }
  }
  if (msg.is_bigendian) {
    throw std::runtime_error("big-endian clouds are not supported");
  }
  // Rows may be padded: a point is where its row and its column say. The sizes are
  // checked so that no product of them is believed before it is known to fit.
  const std::uint64_t row_bytes = static_cast<std::uint64_t>(msg.width) * step;
  const std::uint64_t row_step = std::max<std::uint64_t>(msg.row_step, row_bytes);
  const std::uint64_t size = msg.data.size();
  if (row_bytes > size || (msg.height - 1) > (size - row_bytes) / row_step) {
    throw std::runtime_error(
            "the cloud says " + std::to_string(msg.width) + " x " + std::to_string(msg.height) +
            " points of " + std::to_string(step) + " bytes and brings " + std::to_string(size) +
            " bytes");
  }

  pc.points.resize(count);
  const std::uint8_t * data = msg.data.data();
  std::size_t i = 0;
  for (std::size_t row = 0; row < msg.height; ++row) {
    const std::uint8_t * point = data + row * row_step;
    for (std::size_t column = 0; column < msg.width; ++column, point += step, ++i) {
      auto & out = pc.points[i];
      std::memcpy(&out.x, point + *offsets[0], sizeof(float));
      std::memcpy(&out.y, point + *offsets[1], sizeof(float));
      std::memcpy(&out.z, point + *offsets[2], sizeof(float));
    }
  }
  pc.width = msg.width;
  pc.height = msg.height;
}

crom::sensor_msgs::msg::PointCloud2
perception_to_rosmsg(const PointPerception & perception)
{
  crom::sensor_msgs::msg::PointCloud2 msg = points_to_rosmsg(perception.data);
  msg.header.frame_id = perception.frame_id;
  msg.header.stamp = to_stamp(perception.stamp);
  return msg;
}

crom::sensor_msgs::msg::PointCloud2
points_to_rosmsg(const pcl::PointCloud<pcl::PointXYZ> & cloud)
{
  crom::sensor_msgs::msg::PointCloud2 msg;
  points_to_rosmsg(cloud, msg);
  return msg;
}

void
points_to_rosmsg(
  const pcl::PointCloud<pcl::PointXYZ> & cloud, crom::sensor_msgs::msg::PointCloud2 & msg)
{
  using crom::sensor_msgs::msg::PointField;
  // The layout PCL gives its XYZ points: three floats and one of padding.
  constexpr std::uint32_t kPointStep = 16;
  msg.header.frame_id = cloud.header.frame_id;
  // An organized cloud keeps its shape; any other is one row.
  const bool organized = cloud.height > 1 &&
    static_cast<std::size_t>(cloud.width) * cloud.height == cloud.points.size();
  msg.height = organized ? cloud.height : 1;
  msg.width = organized ? cloud.width : static_cast<std::uint32_t>(cloud.points.size());
  msg.fields.resize(3);
  for (int axis = 0; axis < 3; ++axis) {
    PointField & field = msg.fields[axis];
    field.name.assign(1, static_cast<char>('x' + axis));
    field.offset = static_cast<std::uint32_t>(axis * sizeof(float));
    field.datatype = PointField::FLOAT32;
    field.count = 1;
  }
  msg.is_bigendian = false;
  msg.point_step = kPointStep;
  msg.row_step = kPointStep * msg.width;
  msg.is_dense = cloud.is_dense;
  msg.data.assign(cloud.points.size() * kPointStep, 0);
  std::uint8_t * out = msg.data.data();
  for (const auto & point : cloud.points) {
    std::memcpy(out, &point.x, sizeof(float));
    std::memcpy(out + sizeof(float), &point.y, sizeof(float));
    std::memcpy(out + 2 * sizeof(float), &point.z, sizeof(float));
    out += kPointStep;
  }
}

PointPerceptionsOpsView::PointPerceptionsOpsView(const PointPerceptions & perceptions)
: external_(&perceptions)
{
  start_over();
}

PointPerceptionsOpsView::PointPerceptionsOpsView(const PointPerception & perception)
: owned_(PointPerceptions{})
{
  owned_->push_back(std::make_shared<PointPerception>(perception));
  start_over();
}

PointPerceptionsOpsView::PointPerceptionsOpsView(PointPerceptions && perceptions)
: owned_(std::move(perceptions))
{
  start_over();
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::look_at(const PointPerceptions & perceptions)
{
  owned_.reset();
  external_ = &perceptions;
  start_over();
  return *this;
}

void
PointPerceptionsOpsView::start_over()
{
  const PointPerceptions & perceptions = get_perceptions();
  const std::size_t n = perceptions.size();
  // Never fewer: with fewer sensors for a while, the lists of the others keep their memory.
  indices_.resize(std::max(n, indices_.size()));
  tf_transforms_.resize(n);
  tf_valid_.assign(n, false);
  tf_failed_.assign(n, false);
  all_placed_ = true;
  has_target_frame_ = false;
  collapse_x_ = collapse_y_ = collapse_z_ = false;
  has_post_filter_ = false;

  for (std::size_t i = 0; i < n; ++i) {
    const auto & pptr = perceptions[i];
    auto & idx = indices_[i].indices;
    if (!pptr || !pptr->valid || pptr->data.empty()) {
      idx.clear();
      continue;
    }
    idx.resize(pptr->data.size());
    std::iota(idx.begin(), idx.end(), 0);
  }
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::filter(
  const std::vector<double> & min_bounds,
  const std::vector<double> & max_bounds,
  bool lazy_post_fuse)
{
  if (has_target_frame_ && lazy_post_fuse) {
    has_post_filter_ = true;

    auto fill_bounds = [](const std::vector<double> & src, double dst[3], bool used[3]) {
        for (int k = 0; k < 3; ++k) {
          if (static_cast<std::size_t>(k) < src.size() && !std::isnan(src[k])) {
            used[k] = true;
            dst[k] = src[k];
          } else {
            used[k] = false;
            dst[k] = 0.0;
          }
        }
      };

    fill_bounds(min_bounds, post_min_, use_post_min_);
    fill_bounds(max_bounds, post_max_, use_post_max_);

    return *this;
  }

  const bool use_x_min = min_bounds.size() > 0 && !std::isnan(min_bounds[0]);
  const bool use_y_min = min_bounds.size() > 1 && !std::isnan(min_bounds[1]);
  const bool use_z_min = min_bounds.size() > 2 && !std::isnan(min_bounds[2]);

  const bool use_x_max = max_bounds.size() > 0 && !std::isnan(max_bounds[0]);
  const bool use_y_max = max_bounds.size() > 1 && !std::isnan(max_bounds[1]);
  const bool use_z_max = max_bounds.size() > 2 && !std::isnan(max_bounds[2]);

  const double xmin = use_x_min ? min_bounds[0] : 0.0;
  const double ymin = use_y_min ? min_bounds[1] : 0.0;
  const double zmin = use_z_min ? min_bounds[2] : 0.0;

  const double xmax = use_x_max ? max_bounds[0] : 0.0;
  const double ymax = use_y_max ? max_bounds[1] : 0.0;
  const double zmax = use_z_max ? max_bounds[2] : 0.0;

  const PointPerceptions & perceptions = get_perceptions();
  const std::size_t n = perceptions.size();
  const bool has_tf_array =
    has_target_frame_ && tf_valid_.size() == n && tf_transforms_.size() == n;

  if (!lazy_post_fuse) {
    has_post_filter_ = false;
  }

  for (std::size_t i = 0; i < n; ++i) {
    const auto & pptr = perceptions[i];
    auto & idx_list = indices_[i].indices;

    if (!pptr || !pptr->valid || pptr->data.empty() || idx_list.empty() ||
      (has_tf_array && tf_failed_[i]))
    {
      idx_list.clear();  // Without its transform the bounds cannot be checked: left out
      continue;
    }

    const auto & cloud = pptr->data;

    std::size_t kept = 0;  // In place: never ahead of the one that is read
    const bool apply_tf = has_tf_array && tf_valid_[i];

    for (int idx : idx_list) {
      if (idx < 0 || static_cast<std::size_t>(idx) >= cloud.size()) {
        continue;
      }

      const auto & pt = cloud[idx];
      double x = pt.x;
      double y = pt.y;
      double z = pt.z;

      if (apply_tf) {
        const Eigen::Vector3d p = tf_transforms_[i] * Eigen::Vector3d(pt.x, pt.y, pt.z);
        x = p.x();
        y = p.y();
        z = p.z();
      }

      if (use_x_min && x < xmin) {continue;}
      if (use_y_min && y < ymin) {continue;}
      if (use_z_min && z < zmin) {continue;}

      if (use_x_max && x > xmax) {continue;}
      if (use_y_max && y > ymax) {continue;}
      if (use_z_max && z > zmax) {continue;}

      idx_list[kept++] = idx;
    }

    idx_list.resize(kept);
  }

  return *this;
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::downsample(double resolution)
{
  if (resolution <= 0.0) {
    return *this;
  }

  const double inv_res = 1.0 / resolution;

  const PointPerceptions & perceptions = get_perceptions();
  const std::size_t n = perceptions.size();
  for (std::size_t i = 0; i < n; ++i) {
    const auto & pptr = perceptions[i];
    if (!pptr || !pptr->valid || pptr->data.empty()) {
      continue;
    }

    auto & indices = indices_[i].indices;
    if (indices.size() <= 1) {continue;}

    const auto & cloud = pptr->data;

    // Room for all of them, at most half of the table.
    std::size_t room = std::max<std::size_t>(voxels_.size(), 64);
    while (room < 2 * indices.size()) {room *= 2;}
    if (room != voxels_.size()) {
      voxels_.assign(room, Voxel{});
      voxels_round_ = 0;
    }
    if (++voxels_round_ == 0) {  // Once every 2^32: the old rounds would look new
      std::fill(voxels_.begin(), voxels_.end(), Voxel{});
      voxels_round_ = 1;
    }

    std::size_t write_idx = 0;

    for (std::size_t read_idx = 0; read_idx < indices.size(); ++read_idx) {
      const int idx = indices[read_idx];
      if (idx < 0 || static_cast<std::size_t>(idx) >= cloud.size()) {continue;}

      const auto & pt = cloud[idx];

      const float z_val = collapse_z_ ? collapse_val_z_ : pt.z;

      VoxelKey key{
        static_cast<int>(std::floor(pt.x * inv_res)),
        static_cast<int>(std::floor(pt.y * inv_res)),
        static_cast<int>(std::floor(z_val * inv_res))};

      if (take_voxel(key)) {
        indices[write_idx++] = idx;
      }
    }
    indices.resize(write_idx);
  }

  return *this;
}

bool
PointPerceptionsOpsView::take_voxel(const VoxelKey & key)
{
  // The hash of a voxel is its coordinates one over another: mixed, to spread neighbours.
  const std::uint64_t mixed = VoxelKeyHash{}(key) * 0x9E3779B97F4A7C15ull;
  const std::size_t mask = voxels_.size() - 1;
  for (std::size_t slot = (mixed >> 32) & mask;; slot = (slot + 1) & mask) {
    Voxel & voxel = voxels_[slot];
    if (voxel.round != voxels_round_) {
      voxel.key = key;
      voxel.round = voxels_round_;
      return true;
    }
    if (voxel.key == key) {
      return false;
    }
  }
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::collapse(const std::vector<double> & collapse_dims, bool lazy)
{
  if (lazy) {
    collapse_x_ = collapse_dims.size() > 0 && !std::isnan(collapse_dims[0]);
    collapse_y_ = collapse_dims.size() > 1 && !std::isnan(collapse_dims[1]);
    collapse_z_ = collapse_dims.size() > 2 && !std::isnan(collapse_dims[2]);

    if (collapse_x_) {
      collapse_val_x_ = static_cast<float>(collapse_dims[0]);
    }
    if (collapse_y_) {
      collapse_val_y_ = static_cast<float>(collapse_dims[1]);
    }
    if (collapse_z_) {
      collapse_val_z_ = static_cast<float>(collapse_dims[2]);
    }

    return *this;
  }

  if (!owned_.has_value()) {
    std::fprintf(
      stderr, "[WARN] [PointPerceptionsOpsView]: collapse(..., lazy=false) called on a "
      "non-owning view. Operation ignored.\n");
    return *this;
  }

  auto & container = owned_.value();

  const bool use_x = collapse_dims.size() > 0 && !std::isnan(collapse_dims[0]);
  const bool use_y = collapse_dims.size() > 1 && !std::isnan(collapse_dims[1]);
  const bool use_z = collapse_dims.size() > 2 && !std::isnan(collapse_dims[2]);

  const float vx = use_x ? static_cast<float>(collapse_dims[0]) : 0.0f;
  const float vy = use_y ? static_cast<float>(collapse_dims[1]) : 0.0f;
  const float vz = use_z ? static_cast<float>(collapse_dims[2]) : 0.0f;

  if (!use_x && !use_y && !use_z) {
    return *this;
  }

  for (auto & pptr : container) {
    if (!pptr || !pptr->valid || pptr->data.empty()) {
      continue;
    }
    // A copy of its own: the one it was given may be the value others read.
    auto collapsed = std::make_shared<PointPerception>(*pptr);

    for (auto & pt : collapsed->data) {
      if (use_x) {pt.x = vx;}
      if (use_y) {pt.y = vy;}
      if (use_z) {pt.z = vz;}
    }
    pptr = std::move(collapsed);
  }

  collapse_x_ = collapse_y_ = collapse_z_ = false;

  return *this;
}

pcl::PointCloud<pcl::PointXYZ>
PointPerceptionsOpsView::as_points() const
{
  pcl::PointCloud<pcl::PointXYZ> out;
  as_points(out);
  return out;
}

void
PointPerceptionsOpsView::as_points(pcl::PointCloud<pcl::PointXYZ> & out) const
{
  const PointPerceptions & perceptions = get_perceptions();
  const std::size_t n = perceptions.size();

  std::size_t total_points = 0;
  for (std::size_t i = 0; i < n; ++i) {
    total_points += indices_[i].indices.size();
  }

  out.header.seq = 0;
  out.header.stamp = 0;
  out.header.frame_id.clear();
  out.points.clear();
  if (out.points.capacity() < total_points) {
    // Twice what it had, at least: a few points more in each cycle do not make it grow in each.
    out.points.reserve(std::max(total_points, 2 * out.points.capacity()));
  }
  out.height = 1;
  out.is_dense = false;

  const bool has_tf_array =
    has_target_frame_ && (tf_valid_.size() == n) && (tf_transforms_.size() == n);

  for (std::size_t i = 0; i < n; ++i) {
    const auto & pptr = perceptions[i];
    const auto & idx_list = indices_[i].indices;

    if (!pptr || !pptr->valid || pptr->data.empty() || idx_list.empty()) {
      continue;
    }
    if (has_tf_array && tf_failed_[i]) {
      continue;  // Its points are not in the target frame
    }

    const auto & cloud = pptr->data;
    const bool apply_tf = has_tf_array && tf_valid_[i];

    for (int idx : idx_list) {
      if (idx < 0 || static_cast<std::size_t>(idx) >= cloud.size()) {
        continue;
      }

      const auto & src = cloud[idx];
      Eigen::Vector3d p(src.x, src.y, src.z);

      if (apply_tf) {
        p = tf_transforms_[i] * p;
      }

      double x = p.x();
      double y = p.y();
      double z = p.z();

      if (has_post_filter_) {
        if (use_post_min_[0] && x < post_min_[0]) {continue;}
        if (use_post_min_[1] && y < post_min_[1]) {continue;}
        if (use_post_min_[2] && z < post_min_[2]) {continue;}

        if (use_post_max_[0] && x > post_max_[0]) {continue;}
        if (use_post_max_[1] && y > post_max_[1]) {continue;}
        if (use_post_max_[2] && z > post_max_[2]) {continue;}
      }

      pcl::PointXYZ dst(
        static_cast<float>(x),
        static_cast<float>(y),
        static_cast<float>(z));

      if (collapse_x_) {dst.x = collapse_val_x_;}
      if (collapse_y_) {dst.y = collapse_val_y_;}
      if (collapse_z_) {dst.z = collapse_val_z_;}

      out.points.push_back(dst);
    }
  }

  out.width = static_cast<uint32_t>(out.points.size());
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::fuse(crom::Tf & tf, const std::string & target_frame)
{
  crom::Time unused_stamp;
  place(tf, target_frame, unused_stamp, crom::Time(), nullptr);
  return *this;
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::fuse(
  crom::Tf & tf, const std::string & target_frame, crom::Time & stamp)
{
  place(tf, target_frame, stamp, crom::Time(), nullptr);
  return *this;
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::fuse_at(
  crom::Tf & tf, const std::string & target_frame, crom::Time when,
  const std::string & fixed_frame)
{
  crom::Time unused_stamp;
  place(tf, target_frame, unused_stamp, when, &fixed_frame);
  return *this;
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::fuse_at(
  crom::Tf & tf, const std::string & target_frame, crom::Time when,
  const std::string & fixed_frame, crom::Time & stamp)
{
  place(tf, target_frame, stamp, when, &fixed_frame);
  return *this;
}

void
PointPerceptionsOpsView::place(
  crom::Tf & tf, const std::string & target_frame, crom::Time & stamp, crom::Time when,
  const std::string * fixed_frame)
{
  has_target_frame_ = true;
  target_frame_ = target_frame;
  all_placed_ = true;

  const PointPerceptions & perceptions = get_perceptions();
  const std::size_t n = perceptions.size();

  if (tf_transforms_.size() != n) {
    tf_transforms_.resize(n);
  }
  if (tf_valid_.size() != n) {
    tf_valid_.assign(n, false);
  }
  tf_failed_.assign(n, false);

  // The target at another instant than the stamp is elsewhere, unless it is the fixed frame.
  const bool moves = fixed_frame != nullptr && *fixed_frame != target_frame_;

  for (std::size_t i = 0; i < n; ++i) {
    auto & pptr = perceptions[i];
    if (!pptr) {
      tf_valid_[i] = false;
      continue;
    }

    // What waits for its transform is integrated by its handler, in every cycle: what is
    // read here is never changed.

    if (!pptr->valid || pptr->data.empty()) {
      tf_valid_[i] = false;
      continue;
    }

    // The stamp of what is fused: the latest of the perceptions placed.
    const auto placed = [&stamp, &pptr] {
        if (pptr->stamp != crom::Time() && pptr->stamp > stamp) {
          stamp = pptr->stamp;
        }
      };

    if (!moves && pptr->frame_id == target_frame_) {
      tf_valid_[i] = false;  // Already there: as it is.
      placed();
      continue;
    }

    // Always the transform at the stamp of the data, never the latest. They go on a little
    // ahead of the latest one told (crom::Tf extrapolates); beyond that the perception is
    // left out. A lookup never waits.
    const auto found = moves ?
      tf.at_through(target_frame_, when, pptr->frame_id, pptr->stamp, *fixed_frame) :
      tf.at(target_frame_, pptr->frame_id, pptr->stamp);
    if (!found) {
      // Frequent at startup, before the transforms are told.
      static crom::Throttle rarely(2s);
      if (rarely()) {
        std::fprintf(
          stderr, "[WARN] [PointPerceptionsOpsView]: TF lookup failed in fuse(): %s\n",
          tf.why().c_str());
      }
      tf_valid_[i] = false;
      tf_failed_[i] = true;
      all_placed_ = false;
      continue;
    }
    placed();
    tf_transforms_[i] = to_eigen(found->transform);
    tf_valid_[i] = true;
  }
}

PointPerceptionsOpsView &
PointPerceptionsOpsView::add(
  const pcl::PointCloud<pcl::PointXYZ> points,
  const std::string & frame,
  crom::Time stamp)
{
  if (!owned_.has_value()) {
    std::fprintf(
      stderr, "[ERROR] [PointPerceptionsOpsView]: add() called on a view that does not own "
      "the underlying container.\n");
    return *this;
  }

  auto & container = owned_.value();

  auto p = std::make_shared<PointPerception>();
  p->valid = true;
  p->frame_id = frame;
  p->stamp = stamp;
  p->data = points;

  container.push_back(p);

  indices_.resize(std::max(container.size(), indices_.size()));
  auto & idx = indices_[container.size() - 1].indices;
  idx.resize(points.size());
  std::iota(idx.begin(), idx.end(), 0);

  tf_transforms_.push_back(Eigen::Isometry3d::Identity());
  tf_valid_.push_back(false);
  tf_failed_.push_back(false);

  return *this;
}

crom::Time get_latest_point_perceptions_stamp(const PointPerceptions & perceptions)
{
  crom::Time latest_stamp;
  bool inited = false;
  for (const auto & perception : perceptions) {
    if (!perception) {
      continue;
    }
    if (!inited || perception->stamp > latest_stamp) {
      latest_stamp = perception->stamp;
      inited = true;
    }
  }
  return latest_stamp;
}

crom::Time
PointPerceptionsOpsView::get_latest_stamp() const
{
  return get_latest_point_perceptions_stamp(get_perceptions());
}

}  // namespace easynav

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(easynav::PointPerceptionHandler, easynav::PerceptionHandler)
