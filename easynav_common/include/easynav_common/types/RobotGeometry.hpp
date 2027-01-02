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
/// \brief Declaration of RobotGeometry, HeightBand and LegacyRobotGeometryNames.

#ifndef EASYNAV_COMMON__TYPES__ROBOTGEOMETRY_HPP_
#define EASYNAV_COMMON__TYPES__ROBOTGEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace easynav
{

/// @brief A vertex of the robot's footprint, in the robot frame (m).
struct FootprintPoint
{
  double x {0.0};
  double y {0.0};
};

/**
 * @struct RobotGeometry
 * @brief The robot's shape, shared by everything that needs it.
 *
 * Configured once, in SystemNode ("robot_geometry.*" parameters), and read with
 * get_robot_geometry() (easynav_common/RobotGeometry.hpp).
 */
struct RobotGeometry
{
  RobotGeometry() = default;
  RobotGeometry(
    double radius, double inscribed_radius, double height,
    std::vector<FootprintPoint> footprint = {})
  : radius(radius), inscribed_radius(inscribed_radius), height(height),
    footprint(std::move(footprint)) {}

  double radius {0.3};            ///< Circumscribed: smallest circle containing the robot (m).
  double inscribed_radius {0.3};  ///< Largest circle inside the robot (m). Defaults to radius.
  /// Top of the robot above the floor (m): z in the robot footprint frame, which is on the
  /// floor under the robot and level. Every height of EasyNav is measured there.
  double height {0.5};
  /// Polygon of the robot (robot frame, in order around it). Empty: a circle of \p radius.
  /// When given, \p radius contains it and \p inscribed_radius fits inside it.
  std::vector<FootprintPoint> footprint;
};

/// @brief Clearance over the robot's top that still counts as in its way (m).
constexpr double kHeightHeadroom = 0.05;

/**
 * @struct HeightBand
 * @brief Heights between which a point is in a ground robot's way: above the floor, in the
 * robot footprint frame (z = 0 at the floor).
 */
struct HeightBand
{
  double min {0.0};  ///< Below it: the floor and its noise (m).
  double max {0.0};  ///< Above it: what the robot passes under, the ceiling (m).

  /// @brief Whether \p z is in the band.
  bool contains(double z) const {return z >= min && z <= max;}

  /// @brief Whether it has room: finite and \p min below \p max.
  bool valid() const {return std::isfinite(min) && std::isfinite(max) && min < max;}
};

/// @brief What a ground robot can hit: from \p min_height over the floor to its top, plus
/// kHeightHeadroom.
inline HeightBand obstacle_band(double height, double min_height)
{
  return {min_height, height + kHeightHeadroom};
}

/// @brief Radius of the smallest circle around the robot frame containing \p footprint.
inline double footprint_radius(const std::vector<FootprintPoint> & footprint)
{
  double radius = 0.0;
  for (const auto & p : footprint) {
    radius = std::max(radius, std::hypot(p.x, p.y));
  }
  return radius;
}

/// @brief Whether (\p x, \p y) is inside \p footprint (crossing number).
inline bool footprint_contains(const std::vector<FootprintPoint> & footprint, double x, double y)
{
  bool inside = false;
  for (size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const auto & a = footprint[i];
    const auto & b = footprint[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

/// @brief Distance from (\p x, \p y) to the border of \p footprint.
inline double footprint_border_distance(
  const std::vector<FootprintPoint> & footprint, double x, double y)
{
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const auto & a = footprint[j];
    const auto & b = footprint[i];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    const double t =
      len2 > 0.0 ? std::clamp(((x - a.x) * dx + (y - a.y) * dy) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, std::hypot(x - (a.x + t * dx), y - (a.y + t * dy)));
  }
  return best;
}

/// @brief The free space between the robot's outline (its polygon, else its circle) and
/// (\p x, \p y): 0 if the point is on or inside it.
inline double robot_clearance(const RobotGeometry & geometry, double x, double y)
{
  if (geometry.footprint.size() >= 3) {
    return footprint_contains(geometry.footprint, x, y) ? 0.0 :
           footprint_border_distance(geometry.footprint, x, y);
  }
  return std::max(0.0, std::hypot(x, y) - geometry.radius);
}

/// @brief Whether the segment from (\p ax, \p ay) to (\p bx, \p by) touches \p footprint: an
/// end inside it, or crossing its border. Allocation-free: for the real-time cycle.
inline bool footprint_segment_hits(
  const std::vector<FootprintPoint> & footprint, double ax, double ay, double bx, double by)
{
  if (footprint.size() < 3) {
    return false;
  }
  if (footprint_contains(footprint, ax, ay) || footprint_contains(footprint, bx, by)) {
    return true;
  }
  // Which side of the line o -> a the point b is
  auto side = [](double ox, double oy, double px, double py, double qx, double qy) {
      return (px - ox) * (qy - oy) - (py - oy) * (qx - ox);
    };
  for (size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const auto & c = footprint[j];
    const auto & d = footprint[i];
    const double c_side = side(ax, ay, bx, by, c.x, c.y);
    const double d_side = side(ax, ay, bx, by, d.x, d.y);
    const double a_side = side(c.x, c.y, d.x, d.y, ax, ay);
    const double b_side = side(c.x, c.y, d.x, d.y, bx, by);
    if ((c_side > 0.0) != (d_side > 0.0) && (a_side > 0.0) != (b_side > 0.0)) {
      return true;
    }
  }
  return false;
}

/// @brief How far \p footprint reaches along x, towards \p direction (+1 ahead, -1 behind),
/// at lateral \p y: the largest direction * x of its border there. NaN if it is not that wide.
inline double footprint_reach_along_x(
  const std::vector<FootprintPoint> & footprint, double y, int direction)
{
  double reach = std::numeric_limits<double>::quiet_NaN();
  for (size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const auto & a = footprint[j];
    const auto & b = footprint[i];
    if (y < std::min(a.y, b.y) || y > std::max(a.y, b.y)) {
      continue;
    }
    const double x = a.y == b.y ?
      (direction * a.x > direction * b.x ? a.x : b.x) :
      a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y);
    if (std::isnan(reach) || direction * x > reach) {
      reach = direction * x;
    }
  }
  return reach;
}

/// @brief Radius of the largest circle around the robot frame inside \p footprint (0 if the
/// robot frame is outside it).
inline double footprint_inscribed_radius(const std::vector<FootprintPoint> & footprint)
{
  if (footprint.size() < 3 || !footprint_contains(footprint, 0.0, 0.0)) {
    return 0.0;
  }
  return footprint_border_distance(footprint, 0.0, 0.0);
}

/**
 * @struct LegacyRobotGeometryNames
 * @brief Deprecated parameter names (full names on the node, "" = none) for each field.
 *
 * Components used to declare their own geometry. A value still configured under an old name is
 * applied, with a deprecation warning, unless "robot_geometry.*" configures that field.
 */
struct LegacyRobotGeometryNames
{
  std::string radius;
  std::string inscribed_radius;
  std::string height;
};

}  // namespace easynav

#endif  // EASYNAV_COMMON__TYPES__ROBOTGEOMETRY_HPP_
