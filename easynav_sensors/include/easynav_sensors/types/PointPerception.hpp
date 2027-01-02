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
/// \brief Defines data structures and utilities for representing and processing point-based sensor
/// perceptions.
///
/// This header provides:
/// - \c PointPerception: a concrete class for point cloud data.
/// - \c PointPerceptionHandler: a handler for \c crom::sensor_msgs::msg::LaserScan and
///   \c crom::sensor_msgs::msg::PointCloud2 messages.
/// - \c PointPerceptionsOpsView: an efficient view-based operator class for processing multiple
///   perceptions (filtering, downsampling, fusion, and collapsing) without duplicating memory.
/// - Conversion utilities between ROS messages and PCL point clouds.

#ifndef EASYNAV_SENSORS__TYPES__POINTPERCEPTION_HPP_
#define EASYNAV_SENSORS__TYPES__POINTPERCEPTION_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>
#include <optional>
#include <memory>
#include <tuple>
#include <utility>

#include "Eigen/Geometry"

#include "crom/crom.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl/PointIndices.h"
#include "crom/sensor_msgs/msg/laser_scan.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"
#include "easynav_sensors/types/Perceptions.hpp"
#include "easynav_common/types/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

namespace std
{

/// \brief Custom hash specialization for \c std::tuple<int,int,int>.
template<>
struct hash<std::tuple<int, int, int>>
{
  /// \brief Computes the hash value.
  /// \param key Tuple \c (x,y,z).
  /// \return Hash value for the tuple.
  std::size_t operator()(const std::tuple<int, int, int> & key) const
  {
    std::size_t h1 = std::hash<int>()(std::get<0>(key));
    std::size_t h2 = std::hash<int>()(std::get<1>(key));
    std::size_t h3 = std::hash<int>()(std::get<2>(key));
    return h1 ^ (h2 << 1) ^ (h3 << 2);
  }
};

}  // namespace std

namespace easynav
{

struct PointPerceptionBufferType
{
  pcl::PointCloud<pcl::PointXYZ> data;
  std::string frame;
  crom::Time stamp;
};

/// \class PointPerception
/// \brief Concrete perception class for 3D point cloud data.
///
/// Stores a point cloud of type \c pcl::PointCloud<pcl::PointXYZ> and the common metadata inherited
/// from \ref PerceptionBase.
class PointPerception : public PerceptionBase
{
public:
  /// \brief Group identifier for point perceptions.
  static constexpr std::string_view default_group_ = "points";

  /// \brief Checks if a ROS message type is supported by this perception.
  /// \param t Fully-qualified ROS 2 message type name (e.g., \c "sensor_msgs/msg/PointCloud2").
  /// \return \c true if \p t is \c sensor_msgs/msg/LaserScan or \c sensor_msgs/msg/PointCloud2,
  /// otherwise \c false.
  static inline bool supports_msg_type(std::string_view t)
  {
    return t == "sensor_msgs/msg/LaserScan" ||
           t == "sensor_msgs/msg/PointCloud2";
  }

  PointPerception()
  {
    [[maybe_unused]] static const bool _ = [] {
        ::easynav::NavState::register_printer<PointPerception>(
          [](const PointPerception & perception) {
            std::ostringstream ret;
            ret << "{ " << perception.stamp.seconds()
                << " } PointPerception with " << perception.data.size()
                << " points in frame [" << perception.frame_id
                << "] with ts " << perception.stamp.seconds() << "\n";
            return ret.str();
          });
        return true;
      }();
  }

  // A copy is the perception as its readers see it, which is what goes to the NavState: the
  // clouds that wait for their transform stay with the handler's own.
  PointPerception(const PointPerception & other)
  : PerceptionBase(other), data(other.data)
  {
  }

  PointPerception & operator=(const PointPerception & other)
  {
    PerceptionBase::operator=(other);
    data = other.data;  // Keeps its room: no allocation once it is as large.
    return *this;
  }

  /// \brief The 3D point cloud data associated with this perception.
  pcl::PointCloud<pcl::PointXYZ> data;

  bool pending_available_{false};
  pcl::PointCloud<pcl::PointXYZ> pending_cloud_;
  std::string pending_frame_;
  crom::Time pending_stamp_;

  /// \brief Stores a pending cloud for later integration.
  ///
  /// Taken by exchange: \p cloud and \p frame are left with memory used before, so that whoever
  /// keeps them for the next message allocates nothing (their content means nothing).
  void set_pending_cloud(
    pcl::PointCloud<pcl::PointXYZ> && cloud,
    std::string && frame,
    crom::Time stamp)
  {
    pending_cloud_.swap(cloud);
    pending_frame_.swap(frame);
    pending_stamp_ = stamp;
    pending_available_ = true;
  }


  /// \brief Reads and clears \ref new_data.
  /// \return The value of \ref new_data before it was cleared.
  bool consume_new_data()
  {
    const bool had_new_data = new_data;
    new_data = false;
    return had_new_data;
  }

  /// \brief Resizes the internal point cloud storage.
  /// \param size Number of points to allocate in \ref data.
  void resize(std::size_t size)
  {
    data.points.resize(size);
  }

  /// \brief Makes visible (\ref data) the newest of the clouds that wait whose transform to the
  /// robot is known, or the newest of all if none has it. Allocates nothing once warm: the
  /// clouds that wait exchange their memory, and are never copied.
  void integrate_pending_perceptions(crom::Tf & tf)
  {
    const std::string & robot_frame = get_tf_info().robot_frame;

    // ------------------------------------------------------------------
    // 1. The pending perception joins those that wait, exactly once.
    // ------------------------------------------------------------------
    const bool pushed = pending_available_;
    if (pending_available_) {
      if (waiting_count_ == waiting_.size()) {
        // Full: the oldest gives its place.
        for (std::size_t i = 1; i < waiting_count_; ++i) {
          exchange(waiting_[i - 1], waiting_[i]);
        }
        --waiting_count_;
      }
      PointPerceptionBufferType & item = waiting_[waiting_count_++];
      item.data.swap(pending_cloud_);
      item.frame.swap(pending_frame_);
      item.stamp = pending_stamp_;
      pending_available_ = false;
    }

    if (waiting_count_ == 0) {
      // No candidates at all: keep current visible state as is.
      return;
    }

    // ------------------------------------------------------------------
    // 2. Time went back: what was buffered stamped more than a second after the message that
    //    just came (a simulator that started again, or stamps of another clock) is of another
    //    time, and would stay the newest for ever: the new message is the present.
    // ------------------------------------------------------------------
    constexpr crom::Duration kTimeWentBack {std::chrono::seconds(1)};
    if (pushed && waiting_count_ > 1) {
      const crom::Time arrived = waiting_[waiting_count_ - 1].stamp;
      const auto before = waiting_count_;
      keep_waiting(
        [&](const PointPerceptionBufferType & item) {
          return !(item.stamp - arrived > kTimeWentBack);
        });
      if (waiting_count_ != before && stamp - arrived > kTimeWentBack) {
        stamp = crom::Time();  // What is visible is of that other time too.
      }
    }

    // ------------------------------------------------------------------
    // 3. Find indices:
    //    - newest_idx: newest perception by timestamp (regardless of TF),
    //    - newest_valid_idx: newest perception that has a valid TF.
    // ------------------------------------------------------------------
    std::optional<std::size_t> newest_idx;
    std::optional<std::size_t> newest_valid_idx;

    for (std::size_t i = 0; i < waiting_count_; ++i) {
      const auto & item = waiting_[i];

      // Track newest item overall (used when no TF is valid); on equal stamps, the last received.
      if (!newest_idx || item.stamp >= waiting_[*newest_idx].stamp) {
        newest_idx = i;
      }

      // A lookup never waits and never throws: it is there, or it is not yet.
      const bool has_tf = item.frame == robot_frame ||
        tf.at(robot_frame, item.frame, item.stamp).has_value();

      if (has_tf) {
        if (!newest_valid_idx || item.stamp >= waiting_[*newest_valid_idx].stamp) {
          newest_valid_idx = i;
        }
      }
    }

    // ------------------------------------------------------------------
    // 4. Update visible state: `data` corresponds to
    //      - the newest TF-valid item if any exists, otherwise
    //      - the newest item overall.
    //    new_data is set only when the visible item changes: a plain read
    //    (e.g. from fuse()) must not re-trigger the RT cycle (#162).
    // ------------------------------------------------------------------
    const std::size_t sel_idx = newest_valid_idx ? *newest_valid_idx : *newest_idx;
    const auto & sel = waiting_[sel_idx];
    const bool is_new_msg = pushed && sel_idx == waiting_count_ - 1;  // pushed item is the last
    const bool same_item = sel.stamp == stamp && sel.frame == frame_id;
    if (is_new_msg || !same_item) {
      data = sel.data;        // single deep copy (intentional)
      frame_id = sel.frame;
      stamp = sel.stamp;
      valid = true;           // "valid" means "usable / not too old", not "TF ok"
      new_data = true;
    }

    // ------------------------------------------------------------------
    // 5. What goes on waiting: the newest TF-valid item and any newer items (even if TF is not
    //    yet available). With no TF-valid items, everything, in case TF arrives later.
    // ------------------------------------------------------------------
    if (newest_valid_idx) {
      const crom::Time cutoff_stamp = waiting_[*newest_valid_idx].stamp;
      keep_waiting(
        [&](const PointPerceptionBufferType & item) {return item.stamp >= cutoff_stamp;});
    }
  }

private:
  static void exchange(PointPerceptionBufferType & a, PointPerceptionBufferType & b)
  {
    a.data.swap(b.data);
    a.frame.swap(b.frame);
    std::swap(a.stamp, b.stamp);
  }

  // Those that `keep` says, in their order; the memory of the others stays for the next ones.
  template<typename Keep>
  void keep_waiting(Keep keep)
  {
    std::size_t kept = 0;
    for (std::size_t i = 0; i < waiting_count_; ++i) {
      if (keep(waiting_[i])) {
        if (kept != i) {
          exchange(waiting_[kept], waiting_[i]);
        }
        ++kept;
      }
    }
    waiting_count_ = kept;
  }

  // The clouds that wait for their transform, in the order they arrived: the first
  // waiting_count_ ones. The rest are memory for the next.
  std::array<PointPerceptionBufferType, 10> waiting_;
  std::size_t waiting_count_ {0};
};

/// \class PointPerceptionHandler
/// \brief \ref PerceptionHandler implementation for sensors producing point-based data.
///
/// Supports both \c crom::sensor_msgs::msg::LaserScan and
/// \c crom::sensor_msgs::msg::PointCloud2, converting incoming messages into
/// \ref PointPerception instances.
class PointPerceptionHandler : public PerceptionHandler
{
public:
  /// \brief Largest point cloud message it reads, unless "<sensor>.capacity" says otherwise.
  static constexpr std::size_t kCloudCapacity = 16 * 1024 * 1024;

  void on_initialize() override;
  void add_inputs(crom::Inputs & inputs) override;
  bool cycle_rt(crom::Cycle & cycle) override;

  /// \brief Its perception, as it is now, under the name of the sensor: a PointPerception.
  void set_perception(NavState & nav_state, bool usable = true) override;

  std::shared_ptr<PerceptionBase> get_perception() const override {return perception_data_;}

private:
  /// Leaves out (NaN) the points of cloud_ on the robot itself: within crop_margin_ of its
  /// footprint (polygon, or circle), and not above its top plus crop_margin_, where the robot
  /// was at \p stamp (that of the cloud). Allocation-free.
  void crop_robot(crom::Time stamp);

  std::shared_ptr<PointPerception> perception_data_ {nullptr};
  /// "<sensor>.crop_robot": its points on the robot itself are left out as they arrive (a
  /// sensor that sees the robot's body or legs).
  bool crop_robot_ {false};
  /// "<sensor>.crop_margin": around the robot and over its top, what is still the robot
  /// (sensor noise, legs, the sensor's own mount) (m).
  double crop_margin_ {0.05};
  RobotGeometry geometry_;
  // One of the two, by the type of the sensor. Read in the real-time cycle: no callbacks.
  crom::In<crom::sensor_msgs::msg::LaserScan> scan_in_;
  crom::In<crom::sensor_msgs::msg::PointCloud2> cloud_in_;
  // What it reads the messages into: kept, so that a new one allocates nothing.
  pcl::PointCloud<pcl::PointXYZ> cloud_;
  std::string frame_;
  // The transforms as the real-time cycles see them.
  std::optional<crom::Tf> tf_;
};

/// \brief The points of a point cloud message, as x, y, z. A cloud without points (nothing
/// seen) is a valid perception; a message without x, y and z fields of 32 bits is not.
/// \throws std::runtime_error if the message cannot be read as points.
void convert(const crom::sensor_msgs::msg::PointCloud2 & msg, pcl::PointCloud<pcl::PointXYZ> & pc);

void convert(const crom::sensor_msgs::msg::LaserScan & scan, pcl::PointCloud<pcl::PointXYZ> & pc);

/// \brief The same as points_to_rosmsg(), in \p msg, which keeps its memory (and its header but
/// the frame): for code that makes it in every cycle.
void points_to_rosmsg(
  const pcl::PointCloud<pcl::PointXYZ> & points, crom::sensor_msgs::msg::PointCloud2 & msg);

/// \brief Converts a \ref PointPerception into a \c crom::sensor_msgs::msg::PointCloud2 message.
/// \param perception Perception to convert.
/// \return The resulting ROS \c PointCloud2 message.
crom::sensor_msgs::msg::PointCloud2 perception_to_rosmsg(const PointPerception & perception);

/// \brief Converts a PCL point cloud into a \c crom::sensor_msgs::msg::PointCloud2 message.
/// \param points Input point cloud.
/// \return The resulting ROS \c PointCloud2 message.
crom::sensor_msgs::msg::PointCloud2 points_to_rosmsg(const pcl::PointCloud<pcl::PointXYZ> & points);

/// \typedef PointPerceptions
/// \brief Alias for a vector of shared pointers to \ref PointPerception objects: read, never
/// changed. Those read from the NavState are its own values, not copies (\ref PerceptionsOf).
using PointPerceptions = PerceptionsOf<PointPerception>;

/// \typedef PointPerceptionsReader
/// \brief What a plugin keeps to read the point perceptions in every update, without copies
/// and without allocating (\ref PerceptionsReader).
using PointPerceptionsReader = PerceptionsReader<PointPerception>;

/// \brief The point perceptions in the NavState of the sensors of \p group; of the sensors in
/// no group if it is empty. \see PerceptionsOf for how long they are good.
inline PointPerceptions get_point_perceptions(
  const NavState & nav_state, const std::string & group = "")
{
  return group.empty() ? get_no_group<PointPerception>(nav_state) :
         get_group<PointPerception>(nav_state, group);
}

/// \brief Retrieves the latest timestamp among a set of point-based perceptions.
/// \param perceptions Container of point-based perceptions.
/// \return The most recent timestamp found in \p perceptions, or a default-constructed
/// zero if \p perceptions is empty.
crom::Time get_latest_point_perceptions_stamp(const PointPerceptions & perceptions);

/// \class PointPerceptionsOpsView
/// \brief Provides efficient, non-destructive, chainable operations over a set of point-based
/// perceptions.
///
/// This view enables filtering, downsampling, fusion, and dimensional collapsing across multiple
/// point clouds without duplicating the underlying perceptions. Most operations work lazily by
/// keeping index-based selections and transformation options, and only materialize a new point
/// cloud when required (for example in as_points()).
///
/// Code that looks at the points in every cycle keeps its view, and the cloud it fills, as
/// members: they keep their memory, and nothing is allocated once warm.
///
///     PointPerceptionsOpsView view_;             // Members of the plugin.
///     pcl::PointCloud<pcl::PointXYZ> cloud_;
///     ...
///     view_.look_at(perceptions).downsample(0.1).fuse(tf, frame).as_points(cloud_);
class PointPerceptionsOpsView
{
public:
  /// \struct VoxelKey
  /// \brief Discrete 3D voxel index used for downsampling.
  struct VoxelKey
  {
    /// \brief Discrete coordinates (voxel indices).
    int x, y, z;

    /// \brief Equality comparison.
    /// \param other Voxel key to compare against.
    /// \return \c true if all components are equal, otherwise \c false.
    bool operator==(const VoxelKey & other) const
    {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  /// \struct VoxelKeyHash
  /// \brief Hash functor for \ref VoxelKey.
  struct VoxelKeyHash
  {
    /// \brief Computes the hash value.
    /// \param key Voxel key.
    /// \return Hash value for \p key.
    std::size_t operator()(const VoxelKey & key) const
    {
      std::size_t h1 = std::hash<int>{}(key.x);
      std::size_t h2 = std::hash<int>{}(key.y);
      std::size_t h3 = std::hash<int>{}(key.z);
      return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
  };

  /// \brief A view of nothing yet: see look_at().
  PointPerceptionsOpsView() = default;

  /// \brief Constructs a view over an external container of perceptions.
  /// \param perceptions Constant reference to the source container.
  explicit PointPerceptionsOpsView(const PointPerceptions & perceptions);

  /// \brief Constructs a view from a single PointPerception instance.
  ///
  /// Creates an internal container owning the given perception and
  /// initializes the index set for all its points.
  ///
  /// \param perception The PointPerception to wrap in the view.
  explicit PointPerceptionsOpsView(const PointPerception & perception);

  /// \brief Constructs a view taking ownership of the container.
  /// \param perceptions Rvalue container of perceptions to be owned by the view.
  explicit PointPerceptionsOpsView(PointPerceptions && perceptions);

  PointPerceptionsOpsView(const PointPerceptionsOpsView &) = delete;
  PointPerceptionsOpsView & operator=(const PointPerceptionsOpsView &) = delete;

  PointPerceptionsOpsView(PointPerceptionsOpsView &&) = default;

  /// \brief Starts over, on \p perceptions: as a view just made of them, with the memory this
  /// one already had. They are not copied: they outlive what is done with the view.
  /// \return Reference to \c *this to allow chaining.
  PointPerceptionsOpsView & look_at(const PointPerceptions & perceptions);

  /// \brief Filters all point clouds by axis-aligned bounds.
  ///
  /// When the view has no target frame configured (that is, \c fuse() has not been called),
  /// this method always performs an eager filtering step in the original frame of each sensor,
  /// updating the internal index sets in-place.
  ///
  /// When a target frame has been configured via \c fuse(), the behaviour depends on
  /// \p lazy_post_fuse:
  /// - If \p lazy_post_fuse is \c true (default), the bounds are stored as a post-fuse
  ///   filter in the target frame and are applied lazily during materialization
  ///   (for example, in \c as_points()), without modifying the internal indices.
  /// - If \p lazy_post_fuse is \c false, the method applies the transform to the target
  ///   frame immediately and performs an eager filtering step in that frame, updating
  ///   the internal indices accordingly.
  ///
  /// Components set to \c NaN in \p min_bounds or \p max_bounds leave the corresponding
  /// axis unbounded.
  ///
  /// \param min_bounds Minimum \c [x,y,z] values (use \c NaN to disable per axis).
  /// \param max_bounds Maximum \c [x,y,z] values (use \c NaN to disable per axis).
  /// \param lazy_post_fuse If \c true and a target frame is set, configure a lazy
  ///        post-fuse filter in the target frame; if \c false, always filter eagerly
  ///        (updating indices) in the current frame (sensor or target).
  /// \return Reference to \c *this to allow chaining.
  PointPerceptionsOpsView & filter(
    const std::vector<double> & min_bounds,
    const std::vector<double> & max_bounds,
    bool lazy_post_fuse = true);

  /// \brief Downsamples each perception using a voxel grid.
  /// \param resolution Voxel size in meters.
  /// \return Reference to \c *this to allow chaining.
  PointPerceptionsOpsView & downsample(double resolution);

  /// \brief Collapses dimensions to fixed values (for example, projection onto a plane).
  ///
  /// Components set to \c NaN in \p collapse_dims keep the original values.
  ///
  /// The behaviour depends on \p lazy:
  /// - If \p lazy is \c true (default), the collapse configuration is stored in the view
  ///   and applied lazily when materializing point clouds (for example, in \c as_points()),
  ///   without modifying the underlying perception data.
  /// - If \p lazy is \c false and the view owns its internal container, the collapse is
  ///   applied eagerly by updating the coordinates of all stored points, so subsequent
  ///   operations (filters, fusion, etc.) observe the collapsed geometry. The points changed
  ///   are a copy the view makes: a perception shared with others is never changed.
  ///   On non-owning views, the eager mode is ignored to avoid modifying external data.
  ///
  /// \param collapse_dims Fixed values for each axis (use \c NaN to preserve original values).
  /// \param lazy If \c true, configure collapse lazily for output only; if \c false and the
  ///        view is owning, apply the collapse immediately to the internal point data.
  /// \return Reference to \c *this to allow chaining.
  PointPerceptionsOpsView &
  collapse(const std::vector<double> & collapse_dims, bool lazy = true);

  /// \brief Retrieves all selected points across perceptions as a single concatenated cloud.
  /// \return Concatenated point cloud.
  pcl::PointCloud<pcl::PointXYZ> as_points() const;

  /// \brief The same, in \p out, which keeps its memory: for code that does it in every cycle.
  void as_points(pcl::PointCloud<pcl::PointXYZ> & out) const;

  /// \brief Configures fusion of all perceptions into a common frame.
  ///
  /// This method does not immediately build a fused point cloud. Instead, it stores the target
  /// frame and the required transforms so that subsequent operations (for example filter) and final
  /// materialization (as_points()) work in \p target_frame without duplicating the underlying data.
  ///
  /// Each perception is placed with the transform at its own stamp: sensor data is never
  /// transformed with the transform of another instant.
  ///
  /// A perception whose transform cannot be obtained is left out of filter() and as_points()
  /// until a later fuse() gets it: its points are not in \p target_frame (see all_placed()).
  /// \param tf The transforms of whoever fuses: those of its component, as its cycle sees them.
  /// \param target_frame Frame ID to which all clouds are conceptually transformed.
  /// \return Reference to \c *this to allow chaining.
  PointPerceptionsOpsView & fuse(crom::Tf & tf, const std::string & target_frame);

  /// \brief The same, telling the stamp of what was fused.
  /// \param stamp Raised to the latest stamp of the perceptions placed, if it is later.
  PointPerceptionsOpsView & fuse(
    crom::Tf & tf, const std::string & target_frame, crom::Time & stamp);

  /// \brief Fusion into \p target_frame as it is at \p when: where what each sensor saw at its
  /// stamp is at that instant, through \p fixed_frame, which does not move meanwhile (odom).
  ///
  /// For what moves with the robot (its footprint) when the points are used later than they
  /// were taken. A perception already in \p target_frame is moved too. As fuse() otherwise.
  /// \param tf The transforms of whoever fuses: those of its component, as its cycle sees them.
  /// \param target_frame Frame ID to which all clouds are conceptually transformed.
  /// \param when The instant of \p target_frame the points are wanted at.
  /// \param fixed_frame A frame the world does not move in between the stamps and \p when.
  /// \return Reference to \c *this to allow chaining.
  PointPerceptionsOpsView & fuse_at(
    crom::Tf & tf, const std::string & target_frame, crom::Time when,
    const std::string & fixed_frame);

  /// \brief The same, telling the stamp of what was fused.
  /// \param stamp Raised to the latest stamp of the perceptions placed, if it is later.
  PointPerceptionsOpsView & fuse_at(
    crom::Tf & tf, const std::string & target_frame, crom::Time when,
    const std::string & fixed_frame, crom::Time & stamp);

  /// \brief Whether the last fuse() or fuse_at() placed every valid perception with points:
  /// false if one was left out because its transform is not known.
  bool all_placed() const {return all_placed_;}

  /// \brief Adds a new perception to the current view.
  ///
  /// This method extends the underlying set of perceptions managed by the view.
  /// It does not create a new PointPerceptionsOpsView instance; instead, it
  /// updates the current view in place and returns a reference to \c *this
  /// to allow method chaining.
  ///
  /// The newly added perception becomes part of subsequent operations such as
  /// filtering, fusion, collapsing, and final materialization (as_points()).
  ///
  /// \param points Point cloud to include.
  /// \param frame Frame ID associated with \p points.
  /// \param stamp Timestamp associated with \p points.
  /// \return Reference to \c *this to allow chaining.
  PointPerceptionsOpsView &
  add(
    const pcl::PointCloud<pcl::PointXYZ> points,
    const std::string & frame,
    crom::Time stamp);

  /// \brief Provides a constant reference to the underlying perceptions container.
  /// \return Constant reference to the container.
  const PointPerceptions & get_perceptions() const {return owned_ ? *owned_ : *external_;}

  /// \brief Retrieves the latest timestamp across all perceptions.
  /// \return The most recent timestamp.
  crom::Time get_latest_stamp() const;

private:
  // Every point of every valid perception selected, and no frame, filter or collapse.
  void start_over();
  // Whether \p key was not in the voxels of this round yet; now it is.
  bool take_voxel(const VoxelKey & key);
  // fuse() if \p fixed_frame is null, else fuse_at().
  void place(
    crom::Tf & tf, const std::string & target_frame, crom::Time & stamp, crom::Time when,
    const std::string * fixed_frame);

  inline static const PointPerceptions kNothing {};

  std::optional<PointPerceptions> owned_;      ///< Owned container if moved in.
  const PointPerceptions * external_ {&kNothing};  ///< The perceptions, if not owned.
  std::vector<pcl::PointIndices> indices_;     ///< Filtered indices per perception (or more).

  // The voxels taken by downsample(): an open table that keeps its memory. A slot of another
  // round is free, so that starting a new one costs nothing.
  struct Voxel
  {
    VoxelKey key {0, 0, 0};
    std::uint32_t round {0};
  };
  std::vector<Voxel> voxels_;                  ///< A power of two, at most half full.
  std::uint32_t voxels_round_ {0};

  // Lazy fusion state
  /// True if a common target frame has been configured.
  bool has_target_frame_ {false};
  /// Target frame configured by fuse().
  std::string target_frame_;
  /// Cached transforms from perception frame to target frame.
  std::vector<Eigen::Isometry3d> tf_transforms_;
  /// True if corresponding transform is valid.
  std::vector<bool> tf_valid_;
  /// True if the last fuse() could not get the perception's transform: it is left out.
  std::vector<bool> tf_failed_;
  /// False if the last fuse() left a perception out for lack of its transform.
  bool all_placed_ {true};

  // Lazy collapse state
  bool collapse_x_ {false};                    ///< Collapse X dimension if true.
  bool collapse_y_ {false};                    ///< Collapse Y dimension if true.
  bool collapse_z_ {false};                    ///< Collapse Z dimension if true.
  float collapse_val_x_ {0.0f};                ///< Value used when collapsing X (if enabled).
  float collapse_val_y_ {0.0f};                ///< Value used when collapsing Y (if enabled).
  float collapse_val_z_ {0.0f};                ///< Value used when collapsing Z (if enabled).

  bool has_post_filter_ {false};
  double post_min_[3] {0.0, 0.0, 0.0};
  double post_max_[3] {0.0, 0.0, 0.0};
  bool use_post_min_[3] {false, false, false};
  bool use_post_max_[3] {false, false, false};
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__TYPES__POINTPERCEPTION_HPP_
