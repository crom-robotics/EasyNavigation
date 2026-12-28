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

// How a plugin reads the perceptions the sensors left in the NavState.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_sensors/types/OdometryPerception.hpp"
#include "easynav_sensors/types/Perceptions.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

// Counts what the test asks the heap for, to see that the real-time paths ask for nothing.
namespace
{
std::atomic<std::size_t> allocations {0};
}  // namespace

// Not inlined: the compiler must not pair this malloc with the free of the delete below.
[[gnu::noinline]] void * operator new(std::size_t size)
{
  ++allocations;
  if (void * memory = std::malloc(size == 0 ? 1 : size)) {
    return memory;
  }
  throw std::bad_alloc();
}

[[gnu::noinline]] void operator delete(void * memory) noexcept {std::free(memory);}
[[gnu::noinline]] void operator delete(void * memory, std::size_t) noexcept {std::free(memory);}

using easynav::NavState;
using easynav::PointPerception;
using easynav::PointPerceptions;
using easynav::PointPerceptionsOpsView;
using easynav::PointPerceptionsReader;
using namespace std::chrono_literals;

namespace
{

// A valid perception of `points` points in a row, in the frame `frame`.
PointPerception points_of(std::size_t points, const std::string & frame = "laser")
{
  PointPerception perception;
  perception.valid = true;
  perception.frame_id = frame;
  perception.stamp = crom::Time() + std::chrono::seconds(points);
  for (std::size_t i = 0; i < points; ++i) {
    perception.data.emplace_back(static_cast<float>(i), 1.0f, 2.0f);
  }
  return perception;
}

// How many points each perception has, in order.
std::vector<std::size_t> sizes(const PointPerceptions & perceptions)
{
  std::vector<std::size_t> out;
  for (const auto & perception : perceptions) {
    out.push_back(perception->data.size());
  }
  return out;
}

using Sizes = std::vector<std::size_t>;

}  // namespace

class PerceptionsInNavStateTest : public ::testing::Test
{
protected:
  // The state of a system, the sensors that write in it and a plugin that reads it.
  NavState state_;
  easynav::testing::Sensors sensors_ {state_};
  NavState plugin_ {state_.view("controller_node")};
};

TEST_F(PerceptionsInNavStateTest, WithoutSensorsThereIsNothingToRead)
{
  EXPECT_TRUE(easynav::get_by_type<PointPerception>(plugin_).empty());
  EXPECT_TRUE(easynav::get_no_group<PointPerception>(plugin_).empty());
  EXPECT_TRUE(easynav::get_group<PointPerception>(plugin_, "front").empty());
  EXPECT_TRUE(easynav::get_point_perceptions(plugin_).empty());
  EXPECT_TRUE(easynav::get_point_perceptions(plugin_, "front").empty());
  PointPerceptionsReader reader;
  EXPECT_TRUE(reader.read(plugin_).empty());
  EXPECT_TRUE(PointPerceptionsReader("front").read(plugin_).empty());
  EXPECT_TRUE(PointPerceptionsReader::by_type().read(plugin_).empty());
  // And the views over nothing give nothing.
  EXPECT_TRUE(PointPerceptionsOpsView(reader.read(plugin_)).as_points().empty());
}

TEST_F(PerceptionsInNavStateTest, ByTypeWithoutGroupAndByGroup)
{
  sensors_.tell("c_top", points_of(3));
  sensors_.tell("a_front", points_of(1));
  sensors_.tell("b_rear", points_of(2));
  sensors_.tell("d_side", points_of(4));
  // Things of other types, some with the names a group lists.
  NavState other = state_.view("localizer_node");
  other.set("robot_pose", crom::nav_msgs::msg::Odometry());
  other.set("e_number", 5);
  // "rear" lists, in its order, a sensor, one without data yet and something that is no
  // perception; "low" shares a sensor with it.
  sensors_.group("rear", {"d_side", "b_rear", "z_no_data", "e_number"});
  sensors_.group("low", {"b_rear"});
  other.add_to_group("diagnostics", "robot_pose");

  EXPECT_EQ(sizes(easynav::get_by_type<PointPerception>(plugin_)), (Sizes{1, 2, 3, 4}))
    << "every one, sorted by the name of the sensor";
  EXPECT_EQ(sizes(easynav::get_no_group<PointPerception>(plugin_)), (Sizes{1, 3}));
  EXPECT_EQ(sizes(easynav::get_group<PointPerception>(plugin_, "rear")), (Sizes{4, 2}))
    << "in the order of the group";
  EXPECT_EQ(sizes(easynav::get_group<PointPerception>(plugin_, "low")), (Sizes{2}));
  EXPECT_TRUE(easynav::get_group<PointPerception>(plugin_, "diagnostics").empty());
  EXPECT_TRUE(easynav::get_group<PointPerception>(plugin_, "no_such_group").empty());
  EXPECT_EQ(sizes(easynav::get_point_perceptions(plugin_)), (Sizes{1, 3}));
  EXPECT_EQ(sizes(easynav::get_point_perceptions(plugin_, "rear")), (Sizes{4, 2}));
  // Of another type, the same.
  EXPECT_EQ(easynav::get_by_type<crom::nav_msgs::msg::Odometry>(plugin_).size(), 1u);
  EXPECT_TRUE(easynav::get_no_group<crom::nav_msgs::msg::Odometry>(plugin_).empty());
  EXPECT_TRUE(easynav::get_by_type<easynav::OdometryPerception>(plugin_).empty());

  // The readers a plugin keeps give the same.
  PointPerceptionsReader no_group, also_no_group(""), rear("rear");
  PointPerceptionsReader all = PointPerceptionsReader::by_type();
  EXPECT_EQ(sizes(no_group.read(plugin_)), (Sizes{1, 3}));
  EXPECT_EQ(sizes(also_no_group.read(plugin_)), (Sizes{1, 3}));
  EXPECT_EQ(sizes(rear.read(plugin_)), (Sizes{4, 2}));
  EXPECT_EQ(sizes(all.read(plugin_)), (Sizes{1, 2, 3, 4}));

  // The sensor that had no data gets some; a group changes.
  sensors_.tell("z_no_data", points_of(9));
  sensors_.group("low", {});
  plugin_.begin_cycle();
  EXPECT_EQ(sizes(easynav::get_group<PointPerception>(plugin_, "rear")), (Sizes{4, 2, 9}));
  EXPECT_EQ(sizes(rear.read(plugin_)), (Sizes{4, 2, 9}));
  EXPECT_EQ(sizes(no_group.read(plugin_)), (Sizes{1, 3})) << "b_rear is still of \"rear\"";
  sensors_.group("rear", {});
  EXPECT_EQ(sizes(no_group.read(plugin_)), (Sizes{1, 2, 3, 4, 9}));
  EXPECT_TRUE(rear.read(plugin_).empty());
}

TEST_F(PerceptionsInNavStateTest, WhatIsReadIsTheValueInTheNavStateNotACopy)
{
  sensors_.tell("laser", points_of(1000));
  const PointPerception & value = plugin_.get<PointPerception>("laser");
  const PointPerceptions perceptions = easynav::get_no_group<PointPerception>(plugin_);
  ASSERT_EQ(perceptions.size(), 1u);
  EXPECT_EQ(perceptions[0].get(), &value);
  EXPECT_EQ(perceptions[0]->data.points.data(), value.data.points.data()) << "the same points";
  EXPECT_EQ(perceptions[0].use_count(), 0) << "owned by nobody: the NavState keeps it";
  EXPECT_TRUE(perceptions[0]) << "and yet there";
  PointPerceptionsReader reader;
  EXPECT_EQ(reader.read(plugin_)[0].get(), &value);
  EXPECT_EQ(easynav::get_by_type<PointPerception>(plugin_)[0].get(), &value);

  // It holds still until the next cycle of the reader, whatever the sensors say.
  for (std::size_t points = 1; points <= 20; ++points) {
    sensors_.tell("laser", points_of(points));
    ASSERT_EQ(perceptions[0]->data.size(), 1000u);
    ASSERT_FLOAT_EQ(perceptions[0]->data.points[999].x, 999.0f);
    ASSERT_EQ(reader.read(plugin_)[0]->data.size(), 1000u);
  }
  plugin_.begin_cycle();
  EXPECT_EQ(reader.read(plugin_)[0]->data.size(), 20u);
  // Each view of the state has its own: another plugin is not held by this one.
  NavState another = state_.view("localizer_node");
  sensors_.tell("laser", points_of(21));
  EXPECT_EQ(another.get<PointPerception>("laser").data.size(), 21u);
  EXPECT_EQ(reader.read(plugin_)[0]->data.size(), 20u);
}

TEST_F(PerceptionsInNavStateTest, TheViewsWorkOnThemAndNeverChangeThem)
{
  sensors_.tell("a", points_of(3));
  sensors_.tell("b", points_of(2));
  PointPerception old = points_of(5);
  old.valid = false;
  sensors_.tell("c", old);

  // A view that does not own: the usual one.
  PointPerceptionsReader reader;
  const PointPerceptions & perceptions = reader.read(plugin_);
  ASSERT_EQ(perceptions.size(), 3u);
  PointPerceptionsOpsView view(perceptions);
  EXPECT_EQ(view.as_points().size(), 5u) << "the one that is not valid is left out";
  EXPECT_EQ(view.get_latest_stamp(), crom::Time() + 5s);
  EXPECT_EQ(view.filter({1.0, NAN, NAN}, {NAN, NAN, NAN}).as_points().size(), 3u);
  auto flat = view.collapse({NAN, NAN, 0.0}).as_points();
  ASSERT_EQ(flat.size(), 3u);
  EXPECT_FLOAT_EQ(flat[0].z, 0.0f);

  // One that owns the list, collapsed in place: its own copies are what change.
  PointPerceptionsOpsView owning(easynav::get_no_group<PointPerception>(plugin_));
  owning.collapse({NAN, NAN, 7.0}, false);
  owning.add(points_of(1).data, "extra", crom::Time() + 9s);
  const auto collapsed = owning.as_points();
  ASSERT_EQ(collapsed.size(), 6u);
  EXPECT_FLOAT_EQ(collapsed[0].z, 7.0f);
  ASSERT_EQ(owning.get_perceptions().size(), 4u);
  EXPECT_NE(owning.get_perceptions()[0].get(), &plugin_.get<PointPerception>("a"));
  EXPECT_EQ(owning.get_perceptions()[2].get(), &plugin_.get<PointPerception>("c"))
    << "nothing to collapse in it: as it was";
  // One of a single perception: a copy from the start.
  PointPerceptionsOpsView single(plugin_.get<PointPerception>("b"));
  single.collapse({0.0, 0.0, 0.0}, false);

  for (const char * key : {"a", "b", "c"}) {
    for (const auto & point : plugin_.get<PointPerception>(key).data) {
      ASSERT_FLOAT_EQ(point.y, 1.0f) << key;
      ASSERT_FLOAT_EQ(point.z, 2.0f) << key;
    }
  }
  EXPECT_FLOAT_EQ(plugin_.get<PointPerception>("a").data.points[2].x, 2.0f);
  EXPECT_EQ(easynav::get_latest_point_perceptions_stamp(perceptions), crom::Time() + 5s);
}

TEST_F(PerceptionsInNavStateTest, AReaderSeesANewSensorOrGroupInItsNextRead)
{
  PointPerceptionsReader no_group, front("front");
  const auto read = [&](PointPerceptionsReader & reader) {
      plugin_.begin_cycle();
      return sizes(reader.read(plugin_));
    };
  EXPECT_TRUE(read(no_group).empty());
  sensors_.tell("a", points_of(1));
  EXPECT_EQ(read(no_group), (Sizes{1}));
  // Which sensors there are is looked up only when the keys of the NavState change: new
  // values of the same sensors are read all the same.
  const std::uint64_t version = plugin_.keys_version();
  for (std::size_t points = 2; points <= 6; ++points) {
    sensors_.tell("a", points_of(points));
    EXPECT_EQ(read(no_group), (Sizes{points}));
  }
  EXPECT_EQ(plugin_.keys_version(), version);
  // A sensor appears; one joins a group; a group is made of sensors that were there.
  sensors_.tell("b", points_of(2));
  EXPECT_EQ(read(no_group), (Sizes{6, 2}));
  EXPECT_TRUE(read(front).empty());
  sensors_.group("front", {"b"});
  EXPECT_EQ(read(no_group), (Sizes{6}));
  EXPECT_EQ(read(front), (Sizes{2}));
  sensors_.group("front", {"b", "a", "c"});
  EXPECT_TRUE(read(no_group).empty());
  EXPECT_EQ(read(front), (Sizes{2, 6}));
  sensors_.tell("c", points_of(3));
  EXPECT_EQ(read(front), (Sizes{2, 6, 3}));
  // Something that is no perception changes the keys too: the perceptions are the same.
  state_.view("planner_node").set("path_length", 3.5);
  EXPECT_EQ(read(front), (Sizes{2, 6, 3}));
  EXPECT_TRUE(read(no_group).empty());
}

TEST_F(PerceptionsInNavStateTest, DeclaredSensorsGetTheirFirstDataWithoutAnyLookUpOrAllocation)
{
  // As the sensors node configures: two sensors, one of a group, none with data yet.
  sensors_.declare("a");
  sensors_.declare("b");
  sensors_.group("front", {"b"});
  PointPerceptionsReader no_group, front("front");
  PointPerceptionsReader all = PointPerceptionsReader::by_type();
  // Only the reads are counted: they keep the room of their lists, made with the keys.
  std::size_t allocated = 0;
  const auto read = [&](PointPerceptionsReader & reader) {
      const std::size_t before = allocations.load();
      const PointPerceptions & got = reader.read(plugin_);
      allocated += allocations.load() - before;
      return sizes(got);
    };
  plugin_.begin_cycle();
  EXPECT_TRUE(read(no_group).empty()) << "a sensor without data is not there";
  EXPECT_TRUE(read(front).empty());
  EXPECT_TRUE(read(all).empty());
  const std::uint64_t version = plugin_.keys_version();

  // Their first data, as it comes: no key is made, and reading looks nothing up.
  allocated = 0;
  sensors_.tell("b", points_of(4));
  plugin_.begin_cycle();
  EXPECT_EQ(read(front), (Sizes{4}));
  EXPECT_TRUE(read(no_group).empty());
  sensors_.tell("a", points_of(3));
  plugin_.begin_cycle();
  EXPECT_EQ(read(all), (Sizes{3, 4}));
  EXPECT_EQ(read(no_group), (Sizes{3}));
  EXPECT_EQ(read(front), (Sizes{4}));
  EXPECT_EQ(plugin_.keys_version(), version);
  // The reader of a key is made the first time a view reads its value (outside real time,
  // or in the first cycles): once per key and view, never again.
  const std::size_t first_reads = allocated;
  allocated = 0;
  for (int i = 0; i < 10; ++i) {
    sensors_.tell(i % 2 == 0 ? "a" : "b", points_of(3));
    plugin_.begin_cycle();
    (void)read(all);
    (void)read(no_group);
    (void)read(front);
  }
  EXPECT_EQ(allocated, 0u) << "after " << first_reads << " in the first reads";
}

TEST_F(PerceptionsInNavStateTest, OnceWarmLeavingAndReadingPerceptionsAllocatesNothing)
{
  // What the sensors node does in its real-time cycle, and a plugin in its update.
  const std::string key = "laser";
  NavState sensors = state_.view("sensors_node");
  PointPerceptionsReader reader;
  PointPerception perception = points_of(2000);
  const auto cycle = [&](std::size_t points) {
      perception.data.points.resize(points);  // Never more than it had: no allocation.
      sensors.set(key, perception);
      plugin_.begin_cycle();
      const PointPerceptions & read = reader.read(plugin_);
      return read.size() == 1 && read[0]->data.size() == points ?
             read[0]->data.points.data() : nullptr;
    };
  // Warm: every buffer the NavState keeps for the key has had the largest cloud.
  for (int i = 0; i < 64; ++i) {
    ASSERT_NE(cycle(2000), nullptr);
  }

  std::vector<const pcl::PointXYZ *> read(500, nullptr);
  const std::size_t before = allocations.load();
  for (std::size_t i = 0; i < read.size(); ++i) {
    read[i] = cycle(1 + (i * 37) % 2000);
  }
  EXPECT_EQ(allocations.load() - before, 0u) << "operator new was called in the cycles";
  const std::set<const pcl::PointXYZ *> buffers(read.begin(), read.end());
  EXPECT_EQ(buffers.count(nullptr), 0u) << "every cycle read what the one before left";
  // The clouds (their points are not from operator new) go to the same few buffers.
  EXPECT_LE(buffers.size(), 16u) << "a buffer per cycle would be an allocation per cycle";
}

TEST_F(PerceptionsInNavStateTest, PerceptionsAreShownByTheirPrinters)
{
  // PointPerceptionRegistersPrinterOnConstruction
  auto perception = std::make_shared<PointPerception>(points_of(3, "lidar_frame"));
  state_.set("test_lidar", perception);
  std::string shown = state_.debug_string();
  EXPECT_EQ(
    shown, "test_lidar = { 3 } PointPerception with 3 points in frame [lidar_frame] with ts 3\n\n")
    << shown;

  easynav::OdometryPerception odometry;
  odometry.stamp = crom::Time() + 2s;
  odometry.frame_id = "odom";
  odometry.data.pose.pose.position.x = 1.5;
  odometry.data.twist.twist.linear.x = 0.25;
  NavState another;
  another.set("wheels", odometry);
  shown = another.debug_string();
  EXPECT_EQ(
    shown,
    "wheels = { 2 } OdometryPerception pose = (1.5, 0, 0), twist = (0.25, 0, 0) in frame [odom] "
    "with ts 2\n\n") << shown;
}

TEST_F(PerceptionsInNavStateTest, TheSensorsOfATestWriteAsTheSensorsNode)
{
  sensors_.tell("laser", points_of(2));
  sensors_.group("front", {"laser"});
  EXPECT_EQ(plugin_.get<PointPerception>("laser").data.size(), 2u);
  EXPECT_EQ(plugin_.get_group_keys("front"), (std::vector<std::string>{"laser"}));
  // As in a system: nobody else writes a perception.
  EXPECT_THROW(plugin_.set("laser", points_of(1)), std::runtime_error);
  EXPECT_NO_THROW(state_.view("sensors_node").set("laser", points_of(1)));
}

// ─── The cases of official EasyNav about what is in no group, by type or under one key ───────
// (There they were methods of the NavState; here, the functions of Perceptions.hpp. What they
// give is the value in the NavState itself, which nobody can change: no copy to compare.)

namespace
{

// The sum of the values a list points to.
int sum(const easynav::PerceptionsOf<int> & values)
{
  int total = 0;
  for (const auto & value : values) {
    total += *value;
  }
  return total;
}

// A value of several parts, as a pose.
struct Pose
{
  double x {0.0};
  double y {0.0};
};

}  // namespace

TEST(NavStateTest, GetNoGroupEmptyState)
{
  NavState state;
  EXPECT_TRUE(easynav::get_no_group<int>(state).empty());
  EXPECT_TRUE(easynav::get_no_group<PointPerception>(state).empty());
}

TEST(NavStateTest, GetNoGroupAllInGroup)
{
  NavState state;
  state.set("s1", 1);
  state.set("s2", 2);
  state.set_group("sensors", {"s1", "s2"});
  EXPECT_TRUE(easynav::get_no_group<int>(state).empty());
  EXPECT_EQ(sum(easynav::get_group<int>(state, "sensors")), 3);
}

TEST(NavStateTest, GetNoGroupNoneInAnyGroup)
{
  NavState state;
  state.set("a", 10);
  state.set("b", 20);
  const auto result = easynav::get_no_group<int>(state);
  ASSERT_EQ(result.size(), 2u);
  EXPECT_EQ(sum(result), 30);
  EXPECT_EQ(*result[0], 10) << "sorted by key";
  // A group of other keys changes nothing.
  state.set_group("others", {"c", "d"});
  EXPECT_EQ(sum(easynav::get_no_group<int>(state)), 30);
}

TEST(NavStateTest, GetNoGroupMixed)
{
  NavState state;
  state.set("in_group", 1);
  state.set("not_in_group", 99);
  state.set_group("sensors", {"in_group"});
  const auto result = easynav::get_no_group<int>(state);
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(*result[0], 99);
  // Added to the group later: in none no more; the group set again without it: back.
  state.add_to_group("sensors", "not_in_group");
  EXPECT_TRUE(easynav::get_no_group<int>(state).empty());
  state.set_group("sensors", {"not_in_group"});
  const auto back = easynav::get_no_group<int>(state);
  ASSERT_EQ(back.size(), 1u);
  EXPECT_EQ(*back[0], 1);
}

TEST(NavStateTest, GetNoGroupSpanningMultipleGroups)
{
  NavState state;
  state.set("a", 1);
  state.set("b", 2);
  state.set("c", 3);  // In no group.
  state.set_group("g1", {"a"});
  state.set_group("g2", {"b"});
  const auto result = easynav::get_no_group<int>(state);
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(*result[0], 3);
  // One key in two groups is in a group all the same.
  state.set_group("g3", {"a", "c"});
  EXPECT_TRUE(easynav::get_no_group<int>(state).empty());
}

TEST(NavStateTest, GetNoGroupTypeFilter)
{
  NavState state;
  state.set("int_val", 42);
  state.set("str_val", std::string("hello"));
  const auto ints = easynav::get_no_group<int>(state);
  ASSERT_EQ(ints.size(), 1u);
  EXPECT_EQ(*ints[0], 42);
  const auto strs = easynav::get_no_group<std::string>(state);
  ASSERT_EQ(strs.size(), 1u);
  EXPECT_EQ(*strs[0], "hello");
  EXPECT_TRUE(easynav::get_no_group<double>(state).empty());
}

TEST(NavStateTest, GetNoGroupReturnsSameObject)
{
  NavState state;
  state.set("ungrouped", Pose{7.0, 0.0});
  const auto no_group = easynav::get_no_group<Pose>(state);
  ASSERT_EQ(no_group.size(), 1u);
  EXPECT_EQ(no_group[0].get(), &state.get<Pose>("ungrouped"));
  // Set by pointer: the object of who set it.
  const auto object = std::make_shared<Pose>(Pose{8.0, 0.0});
  state.set("by_pointer", object);
  const auto both = easynav::get_no_group<Pose>(state);
  ASSERT_EQ(both.size(), 2u);
  EXPECT_EQ(both[0].get(), object.get());
  EXPECT_EQ(state.get_ptr<Pose>("by_pointer").get(), object.get());
  // A new value is another object: what was read holds still until the next cycle.
  state.set("ungrouped", Pose{77.0, 0.0});
  EXPECT_DOUBLE_EQ(easynav::get_no_group<Pose>(state)[1]->x, 77.0) << "its own view sets it";
  NavState reader = state.view("reader");
  const auto kept = easynav::get_no_group<Pose>(reader);
  state.set("ungrouped", Pose{78.0, 0.0});
  EXPECT_DOUBLE_EQ(kept[1]->x, 77.0);
  EXPECT_EQ(easynav::get_no_group<Pose>(reader)[1].get(), kept[1].get());
  reader.begin_cycle();
  EXPECT_DOUBLE_EQ(easynav::get_no_group<Pose>(reader)[1]->x, 78.0);
}

TEST(NavStateTest, GetNoGroupExcludesGroupedButNotUngroupedSameType)
{
  // Two sensors of the same type: one in a group, one not.
  NavState state;
  state.set("lidar_a", Pose{1.0, 0.0});
  state.set("lidar_b", Pose{2.0, 0.0});
  state.set_group("points", {"lidar_a"});
  const auto result = easynav::get_no_group<Pose>(state);
  ASSERT_EQ(result.size(), 1u);
  EXPECT_DOUBLE_EQ(result[0]->x, 2.0);
  const auto grouped = easynav::get_group<Pose>(state, "points");
  ASSERT_EQ(grouped.size(), 1u);
  EXPECT_DOUBLE_EQ(grouped[0]->x, 1.0);
}

TEST(NavStateTest, GetByTypeReturnsSameObjects)
{
  NavState state;
  state.set("sensor_a", Pose{3.0, 0.0});
  state.set("number", 5);
  const auto by_type = easynav::get_by_type<Pose>(state);
  ASSERT_EQ(by_type.size(), 1u);
  EXPECT_EQ(by_type[0].get(), &state.get<Pose>("sensor_a"));
  EXPECT_EQ(by_type[0].use_count(), 0) << "owned by nobody: the NavState keeps it";
}

TEST(NavStateTest, GetGroupReturnsSameObjects)
{
  NavState state;
  state.set("s1", Pose{1.0, 0.0});
  state.set("s2", Pose{2.0, 0.0});
  state.set_group("sensors", {"s2", "s1"});
  const auto group = easynav::get_group<Pose>(state, "sensors");
  ASSERT_EQ(group.size(), 2u);
  EXPECT_EQ(group[0].get(), &state.get<Pose>("s2")) << "in the order of the group";
  EXPECT_EQ(group[1].get(), &state.get<Pose>("s1"));
}

TEST(NavStateTest, GetToVectorFromGroupReturnsAllMembers)
{
  // The name of a group is no key: its members are read one by one, or with get_group().
  NavState state;
  state.set("laser1", 10);
  state.set("laser2", 20);
  state.set_group("points", {"laser1", "laser2"});
  EXPECT_TRUE(easynav::get_to_vector<int>(state, "points").empty());
  const auto r1 = easynav::get_to_vector<int>(state, "laser1");
  const auto r2 = easynav::get_to_vector<int>(state, "laser2");
  ASSERT_EQ(r1.size(), 1u);
  ASSERT_EQ(r2.size(), 1u);
  EXPECT_EQ(*r1[0], 10);
  EXPECT_EQ(*r2[0], 20);
  EXPECT_EQ(sum(easynav::get_group<int>(state, "points")), 30);
}

TEST(NavStateTest, GetToVectorFromSingleKeyWrapsInVector)
{
  NavState state;
  state.set("imu", 99);
  const auto result = easynav::get_to_vector<int>(state, "imu");
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(*result[0], 99);
}

TEST(NavStateTest, GetToVectorMissingKeyReturnsEmpty)
{
  NavState state;
  EXPECT_TRUE(easynav::get_to_vector<int>(state, "nonexistent").empty());
  EXPECT_TRUE(easynav::get_to_vector<int>(state, "").empty());
  // Once somebody sets it, it is there.
  state.view("writer").set("nonexistent", 4);
  ASSERT_EQ(easynav::get_to_vector<int>(state, "nonexistent").size(), 1u);
}

TEST(NavStateTest, GetToVectorTypeMismatchReturnsEmpty)
{
  NavState state;
  state.set("sensor", std::string("lidar"));
  EXPECT_TRUE(easynav::get_to_vector<int>(state, "sensor").empty());
  ASSERT_EQ(easynav::get_to_vector<std::string>(state, "sensor").size(), 1u);
  EXPECT_EQ(*easynav::get_to_vector<std::string>(state, "sensor")[0], "lidar");
}

TEST(NavStateTest, GetToVectorGroupTakesPriorityOverValue)
{
  NavState state;
  state.set("laser1", 1);
  state.set("laser2", 2);
  state.set_group("points", {"laser1", "laser2"});
  EXPECT_TRUE(easynav::get_to_vector<int>(state, "points").empty());
  const auto single = easynav::get_to_vector<int>(state, "laser1");
  ASSERT_EQ(single.size(), 1u);
  EXPECT_EQ(*single[0], 1);
  // Here a group and a key may share a name: each is what it is.
  state.set("points", 7);
  ASSERT_EQ(easynav::get_to_vector<int>(state, "points").size(), 1u);
  EXPECT_EQ(*easynav::get_to_vector<int>(state, "points")[0], 7);
  EXPECT_EQ(sum(easynav::get_group<int>(state, "points")), 3);
}

TEST(NavStateTest, GetToVectorReturnsSameObject)
{
  NavState state;
  state.set("sensor_b", Pose{0.0, 5.0});
  const auto list = easynav::get_to_vector<Pose>(state, "sensor_b");
  ASSERT_EQ(list.size(), 1u);
  EXPECT_EQ(list[0].get(), &state.get<Pose>("sensor_b"));
  EXPECT_DOUBLE_EQ(list[0]->y, 5.0);
}
