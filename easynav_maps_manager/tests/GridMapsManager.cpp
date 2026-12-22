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
/// \brief A maps manager for the tests: it leaves a grid it counts in the navigation state.

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "crom/nav_msgs/msg/occupancy_grid.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_core/MapsManagerBase.hpp"

namespace easynav_maps_manager_tests
{

/// Each update() leaves, as official maps managers do:
///  - "<key>.base", by value, once: the map it starts from (every cell 0);
///  - "<key>", by value or by pointer (".by_pointer"): a grid whose cells are the number of
///    the update, or one more than those of the map ".after" names (a plugin before it);
///  - "<key>_time": the time of the cycle.
/// From the update ".fail_from" on (0: never) it throws before leaving anything.
class GridMapsManager : public easynav::MapsManagerBase
{
public:
  using Grid = crom::nav_msgs::msg::OccupancyGrid;

  void on_initialize() override
  {
    key_ = parameter("key", "map");
    base_key_ = key_ + ".base";
    time_key_ = key_ + "_time";
    after_ = parameter("after", "");
    by_pointer_ = parameter("by_pointer", false);
    fail_from_ = parameter("fail_from", 0);
    grid_.header.frame_id = "map";
    grid_.info.resolution = 0.05F;
    grid_.info.width = static_cast<std::uint32_t>(parameter("width", 2));
    grid_.info.height = static_cast<std::uint32_t>(parameter("height", 3));
    grid_.data.assign(static_cast<std::size_t>(grid_.info.width) * grid_.info.height, 0);
  }

protected:
  void update(easynav::NavState & nav_state) override
  {
    ++updates_;
    if (fail_from_ > 0 && updates_ >= fail_from_) {throw std::runtime_error("update fails");}

    if (!nav_state.has(base_key_)) {
      nav_state.set(base_key_, grid_);
    }

    std::int8_t cell = static_cast<std::int8_t>(updates_ % 100);
    if (!after_.empty()) {
      // What the plugin before this one left in this same cycle.
      const Grid & before = nav_state.get<Grid>(after_);
      cell = static_cast<std::int8_t>((before.data.empty() ? 0 : before.data.front()) + 1);
    }
    grid_.header.stamp = easynav::to_stamp(cycle().now());
    grid_.data.assign(grid_.data.size(), cell);

    if (by_pointer_) {
      // A new object each time: what the navigation state has is never changed.
      nav_state.set(key_, std::make_shared<Grid>(grid_));
    } else {
      nav_state.set(key_, grid_);
    }
    nav_state.set(time_key_, cycle().now());
  }

private:
  std::string key_;
  std::string base_key_;
  std::string time_key_;
  std::string after_;
  bool by_pointer_ {false};
  std::int64_t fail_from_ {0};
  std::int64_t updates_ {0};
  Grid grid_;
};

}  // namespace easynav_maps_manager_tests

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav_maps_manager_tests::GridMapsManager, easynav::MapsManagerBase)
