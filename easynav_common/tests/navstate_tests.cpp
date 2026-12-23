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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"

using easynav::NavState;

namespace
{

// A value that says how often it was copied or made.
struct Counted
{
  Counted() {++made;}
  explicit Counted(int number)
  : number(number) {++made;}
  Counted(const Counted & other)
  : number(other.number) {++made;}
  Counted & operator=(const Counted & other) = default;
  int number {0};
  static inline std::atomic<int> made {0};
};

// What a call throws, as text; empty if nothing.
template<typename F>
std::string thrown_by(F && call)
{
  try {
    call();
  } catch (const std::runtime_error & e) {
    return e.what();
  }
  return "";
}

TEST(NavStateTest, AValueSetIsTheValueGot)
{
  NavState state;
  EXPECT_FALSE(state.has("speed"));
  state.set("speed", 1.5);
  state.set("name", std::string("kobuki"));
  EXPECT_TRUE(state.has("speed"));
  EXPECT_DOUBLE_EQ(state.get<double>("speed"), 1.5);
  EXPECT_EQ(state.get<std::string>("name"), "kobuki");
  EXPECT_EQ(state.get_safe<std::string>("name"), "kobuki");
  EXPECT_EQ(*state.get_ptr<std::string>("name"), "kobuki");
}

TEST(NavStateTest, AKeyNobodySetThrowsAndSaysWhich)
{
  NavState state;
  EXPECT_EQ(thrown_by([&] {(void)state.get<int>("path");}), "Key not found in get: path");
  EXPECT_EQ(thrown_by([&] {(void)state.get_ptr<int>("path");}), "Key not found in get_ptr: path");
  EXPECT_EQ(thrown_by([&] {(void)state.get_safe<int>("path");}), "Key not found in get: path");
}

TEST(NavStateTest, AKeyHasOneTypeThatOfItsFirstValue)
{
  NavState state;
  state.set("count", 3);
  const std::string wrong_set = thrown_by([&] {state.set("count", 3.0);});
  EXPECT_NE(wrong_set.find("Type mismatch in set(\"count\")"), std::string::npos) << wrong_set;
  EXPECT_NE(wrong_set.find("stored type   : int"), std::string::npos) << wrong_set;
  EXPECT_NE(wrong_set.find("provided type : double"), std::string::npos) << wrong_set;
  const std::string wrong_get = thrown_by([&] {(void)state.get<double>("count");});
  EXPECT_NE(wrong_get.find("Type mismatch in get(\"count\")"), std::string::npos) << wrong_get;
  EXPECT_NE(wrong_get.find("requested type: double"), std::string::npos) << wrong_get;
  // Nothing changed.
  EXPECT_EQ(state.get<int>("count"), 3);
  EXPECT_NE(
    thrown_by([&] {state.set("count", std::make_shared<double>(1.0));}).find("Type mismatch"),
    std::string::npos);
}

TEST(NavStateTest, AKeyHasOneWriterTheViewThatFirstSetIt)
{
  NavState state;
  NavState planner = state.view("planner_node");
  NavState controller = state.view("controller_node");
  EXPECT_EQ(planner.owner(), "planner_node");
  planner.set("path", 1);
  planner.set("path", 2);
  EXPECT_EQ(
    thrown_by([&] {controller.set("path", 3);}),
    "Another writer in set(\"path\"): it is written by 'planner_node', not by 'controller_node'");
  EXPECT_NE(
    thrown_by([&] {controller.set("path", std::make_shared<int>(3));}).find("Another writer"),
    std::string::npos);
  // Everybody reads it, and it is as its writer left it.
  EXPECT_EQ(controller.get<int>("path"), 2);
  // Two views of the same owner (its two cycles) are one writer.
  NavState planner_rt = state.view("planner_node");
  planner_rt.set("path", 4);
  planner.begin_cycle();
  EXPECT_EQ(planner.get<int>("path"), 4);
}

TEST(NavStateTest, AKeyOpenedIsSetByAnyView)
{
  NavState state;
  NavState goals = state.view("goal_manager");
  NavState recovery = state.view("recovery_node");
  state.allow_any_writer("navigation_paused");
  goals.set("navigation_paused", false);
  recovery.set("navigation_paused", true);
  EXPECT_TRUE(goals.get<bool>("navigation_paused"));
  // Opened after its first value, too.
  goals.set("cancel", false);
  EXPECT_NE(thrown_by([&] {recovery.set("cancel", true);}), "");
  state.allow_any_writer("cancel");
  recovery.set("cancel", true);
  EXPECT_TRUE(goals.get<bool>("cancel"));
}

TEST(NavStateTest, AViewKeepsStillWhatItReadUntilItsNextCycle)
{
  NavState state;
  NavState writer = state.view("localizer_node");
  NavState reader = state.view("controller_node");
  writer.set("robot_pose", 1);
  writer.set("map", 10);
  const int & seen = reader.get<int>("robot_pose");
  writer.set("robot_pose", 2);
  writer.set("map", 20);
  // The same value, at the same place, however often it is asked for.
  EXPECT_EQ(seen, 1);
  EXPECT_EQ(reader.get<int>("robot_pose"), 1);
  EXPECT_EQ(&reader.get<int>("robot_pose"), &seen);
  EXPECT_EQ(*reader.get_ptr<int>("robot_pose"), 1);
  // A key not read yet in this cycle is the latest.
  EXPECT_EQ(reader.get<int>("map"), 20);
  // The writer's own view is a view like any other.
  EXPECT_EQ(writer.get<int>("robot_pose"), 2);
  reader.begin_cycle();
  EXPECT_EQ(reader.get<int>("robot_pose"), 2);
  EXPECT_EQ(reader.get<int>("map"), 20);
}

TEST(NavStateTest, AViewSeesAtOnceWhatItSetsItself)
{
  NavState state;
  NavState maps = state.view("maps_manager_node");
  NavState planner = state.view("planner_node");
  maps.set("map", 1);
  EXPECT_EQ(maps.get<int>("map"), 1);
  EXPECT_EQ(planner.get<int>("map"), 1);
  // Read and then written in the same cycle: its own value, by copy or by pointer.
  maps.set("map", 2);
  EXPECT_EQ(maps.get<int>("map"), 2);
  maps.set("map", std::make_shared<int>(3));
  EXPECT_EQ(maps.get<int>("map"), 3);
  EXPECT_EQ(*maps.get_ptr<int>("map"), 3);
  // Another view still keeps what it read, until its next cycle.
  EXPECT_EQ(planner.get<int>("map"), 1);
  planner.begin_cycle();
  EXPECT_EQ(planner.get<int>("map"), 3);
  // A key written before it is ever read.
  maps.set("map.base", 7);
  maps.set("map.base", 8);
  EXPECT_EQ(maps.get<int>("map.base"), 8);
  // What another view of the same owner sets is seen from the next cycle, as anybody's.
  NavState maps_rt = state.view("maps_manager_node");
  maps_rt.set("map", 9);
  EXPECT_EQ(maps.get<int>("map"), 3);
  maps.begin_cycle();
  EXPECT_EQ(maps.get<int>("map"), 9);
}

TEST(NavStateTest, APointerGotOutlivesTheCycleAndTheValue)
{
  NavState state;
  state.set("plan", std::string("first"));
  const std::shared_ptr<const std::string> kept = state.get_ptr<std::string>("plan");
  state.begin_cycle();
  for (int i = 0; i < 20; ++i) {
    state.set("plan", std::string("later ") + std::to_string(i));
    state.begin_cycle();
  }
  EXPECT_EQ(*kept, "first");
  EXPECT_EQ(state.get<std::string>("plan"), "later 19");
}

TEST(NavStateTest, AValueSetByPointerIsNotCopied)
{
  NavState state;
  Counted::made = 0;
  const auto map = std::make_shared<Counted>(7);
  state.set("map", map);
  EXPECT_EQ(&state.get<Counted>("map"), map.get());
  EXPECT_EQ(state.get_ptr<Counted>("map").get(), map.get());
  EXPECT_EQ(Counted::made, 1);
  // A pointer to something constant is the same key and type.
  const std::shared_ptr<const Counted> other = std::make_shared<Counted>(8);
  state.set("map", other);
  state.begin_cycle();
  EXPECT_EQ(state.get<Counted>("map").number, 8);
}

TEST(NavStateTest, AWriterReusesItsBuffersOnceWarm)
{
  NavState state;
  NavState writer = state.view("controller_node");
  NavState reader = state.view("system_node");
  Counted::made = 0;
  std::set<const Counted *> places;
  // A reader that keeps the value of every cycle still while the writer goes on.
  for (int i = 0; i < 200; ++i) {
    writer.set("cmd_vel", Counted(i));
    reader.begin_cycle();
    const Counted & seen = reader.get<Counted>("cmd_vel");
    EXPECT_EQ(seen.number, i);
    places.insert(&seen);
    writer.set("cmd_vel", Counted(-i));
    EXPECT_EQ(seen.number, i) << "a value read is never written again";
  }
  // Three buffers at most: the one the reader holds, the latest, and the one being filled.
  EXPECT_LE(places.size(), 3u);
  // 400 temporaries, and one copy for each buffer: nothing is allocated once warm.
  EXPECT_LE(Counted::made, 400 + 3);
}

TEST(NavStateTest, ManyReadersThatKeepValuesNeverSeeThemChange)
{
  NavState state;
  NavState writer = state.view("writer");
  writer.set("value", Counted(0));
  // As many views as a key can have, each holding a different value.
  std::vector<NavState> readers;
  std::vector<const Counted *> seen;
  for (int i = 1; i <= 16; ++i) {
    readers.push_back(state.view("reader"));
    seen.push_back(&readers.back().get<Counted>("value"));
    writer.set("value", Counted(i));
  }
  for (int i = 0; i < 16; ++i) {
    EXPECT_EQ(seen[i]->number, i);
  }
  // One more is told that there is no room for it, and nothing changes for the others.
  NavState one_more = state.view("reader");
  EXPECT_THROW((void)one_more.get<Counted>("value"), crom::Error);
  EXPECT_TRUE(one_more.has("value"));
  EXPECT_EQ(seen[0]->number, 0);
}

TEST(NavStateTest, GroupsGiveTheValuesOfTheirKeysTogether)
{
  NavState state;
  state.set("scan.front", 1);
  state.set("scan.back", 2);
  EXPECT_FALSE(state.has_group("scans"));
  EXPECT_TRUE(state.get_group_keys("scans").empty());
  EXPECT_TRUE(state.get_group_names().empty());
  EXPECT_EQ(
    thrown_by([&] {(void)state.get_group<int>("scans");}),
    "Group key not found in get_group: scans");
  state.set_group("scans", {"scan.front"});
  state.add_to_group("scans", "scan.back");
  state.add_to_group("scans", "scan.back");
  state.add_to_group("clouds", "cloud.top");
  EXPECT_TRUE(state.has_group("scans"));
  EXPECT_EQ(state.get_group_keys("scans"), (std::vector<std::string>{"scan.front", "scan.back"}));
  // Every group there is, by name, also for another view of the state.
  EXPECT_EQ(state.get_group_names(), (std::vector<std::string>{"clouds", "scans"}));
  EXPECT_EQ(state.view("reader").get_group_names().size(), 2u);
  const auto scans = state.get_group<int>("scans");
  ASSERT_EQ(scans.size(), 2u);
  EXPECT_EQ(*scans[0], 1);
  EXPECT_EQ(*scans[1], 2);
  // A key of the group that nobody set, or of another type.
  const std::string missing = thrown_by([&] {(void)state.get_group<int>("clouds");});
  EXPECT_EQ(missing, "Key not found in get_ptr: cloud.top");
  const std::string wrong = thrown_by([&] {(void)state.get_group<double>("scans");});
  EXPECT_NE(wrong.find("Type mismatch"), std::string::npos);
  EXPECT_EQ(state.keys_of<int>(), (std::vector<std::string>{"scan.back", "scan.front"}));
  EXPECT_TRUE(state.keys_of<double>().empty());
}

TEST(NavStateTest, TheVersionOfTheKeysChangesOnlyWhenTheKeysOrTheGroupsDo)
{
  NavState state;
  NavState writer = state.view("writer");
  NavState reader = state.view("reader");
  std::uint64_t last = reader.keys_version();
  const auto changed = [&] {
      const std::uint64_t now = reader.keys_version();
      const bool different = now != last;
      last = now;
      return different;
    };
  EXPECT_FALSE(changed());
  // The first value of a key, by copy or by pointer; not the following ones.
  writer.set("a", 1);
  EXPECT_TRUE(changed());
  EXPECT_EQ(reader.keys_of<int>(), (std::vector<std::string>{"a"})) << "seen with the change";
  for (int i = 0; i < 5; ++i) {
    writer.set("a", i);
  }
  EXPECT_FALSE(changed());
  writer.set("b", std::make_shared<int>(2));
  EXPECT_TRUE(changed());
  writer.set("b", std::make_shared<int>(3));
  writer.set("b", 4);
  EXPECT_FALSE(changed());
  // Reading changes nothing, nor a set that is refused.
  (void)reader.get<int>("a");
  (void)reader.has("zzz");
  (void)reader.keys_of<int>();
  EXPECT_THROW(reader.set("a", 9), std::runtime_error);
  EXPECT_THROW(writer.set("a", 9.5), std::runtime_error);
  EXPECT_FALSE(changed());
  // The groups: made, added to, set again.
  writer.set_group("numbers", {"a"});
  EXPECT_TRUE(changed());
  writer.add_to_group("numbers", "b");
  EXPECT_TRUE(changed());
  writer.add_to_group("others", "c");
  EXPECT_TRUE(changed());
  writer.set_group("numbers", {});
  EXPECT_TRUE(changed());
  // The same number for every view of the state, and its own for another state.
  EXPECT_EQ(state.keys_version(), writer.keys_version());
  EXPECT_EQ(NavState().keys_version(), 0u);
}

TEST(NavStateTest, ItShowsEveryKeySortedWithThePrinterOfItsType)
{
  NavState state;
  state.set("b.count", 3);
  state.set("a.name", std::string("kobuki"));
  state.set("c.ok", true);
  state.set("d.list", std::vector<std::string>{"x", "y"});
  state.set("e.thing", Counted(5));
  EXPECT_EQ(
    state.debug_string(),
    "a.name = kobuki\nb.count = 3\nc.ok = true\nd.list = 2 [x, y]\n"
    "e.thing = <(anonymous namespace)::Counted>\n");
  NavState::register_printer<Counted>(
    [](const Counted & counted) {return "counted " + std::to_string(counted.number);});
  EXPECT_NE(state.debug_string().find("e.thing = counted 5\n"), std::string::npos);
  EXPECT_EQ(NavState().debug_string(), "");
}

TEST(NavStateTest, ThreadsThatWriteAndReadSeeWholeValuesInOrder)
{
  NavState state;
  NavState writer = state.view("writer");
  // A value whose parts must agree: torn if read while written.
  struct Pair
  {
    std::vector<int> numbers;
  };
  writer.set("pair", Pair{std::vector<int>(64, 0)});
  std::atomic<bool> stop {false};
  std::atomic<int> torn {0}, backwards {0}, reads {0};
  std::vector<std::thread> readers;
  for (int r = 0; r < 3; ++r) {
    readers.emplace_back(
      [&] {
        NavState mine = state.view("reader");
        int last = 0;
        while (!stop) {
          mine.begin_cycle();
          const Pair & pair = mine.get<Pair>("pair");
          const int first = pair.numbers.front();
          for (const int number : pair.numbers) {
            if (number != first) {++torn;}
          }
          // Still the same a moment later.
          if (mine.get<Pair>("pair").numbers.back() != first) {++torn;}
          if (first < last) {++backwards;}
          last = first;
          ++reads;
        }
      });
  }
  for (int i = 1; i <= 20000; ++i) {
    writer.set("pair", Pair{std::vector<int>(64, i)});
  }
  stop = true;
  for (auto & reader : readers) {
    reader.join();
  }
  EXPECT_EQ(torn, 0);
  EXPECT_EQ(backwards, 0);
  EXPECT_GT(reads, 0);
  writer.begin_cycle();
  EXPECT_EQ(writer.get<Pair>("pair").numbers.front(), 20000);
}

TEST(NavStateTest, AKeyCountsHowOftenItWasSet)
{
  NavState state;
  NavState goals = state.view("system_node");
  NavState planner = state.view("planner_node");
  EXPECT_EQ(planner.changes("goals"), 0u);
  goals.set("goals", 1);
  EXPECT_EQ(planner.changes("goals"), 1u);
  // The same value again is a change too; by pointer as well.
  goals.set("goals", 1);
  goals.set("goals", std::make_shared<int>(2));
  EXPECT_EQ(planner.changes("goals"), 3u);
  EXPECT_EQ(goals.changes("goals"), 3u);
  // Known at once, whatever the view keeps still; a refused set does not count.
  EXPECT_EQ(planner.get<int>("goals"), 2);
  goals.set("goals", 5);
  EXPECT_EQ(planner.get<int>("goals"), 2);
  EXPECT_EQ(planner.changes("goals"), 4u);
  EXPECT_THROW(planner.set("goals", 9), std::runtime_error);
  EXPECT_THROW(goals.set("goals", 9.5), std::runtime_error);
  EXPECT_EQ(planner.changes("goals"), 4u);
  EXPECT_EQ(planner.changes("path"), 0u);
}

TEST(NavStateTest, AnyThreadUsesItWhileLoopsOfCromRun)
{
  // As EasyNav has it: stages of loops that CROM runs in threads of its own, each with its
  // view, and somebody who looks and writes from outside meanwhile.
  easynav::testing::Domain domain;
  crom::Component node("node", "/", easynav::testing::Parameters().arguments());
  NavState state;
  NavState fast = state.view("node");
  NavState slow = state.view("node");
  NavState outside = state.view("outside");
  int fast_steps = 0, slow_steps = 0, slow_seen_by_fast = 0, fast_seen_by_slow = 0;

  auto fast_schedule = crom::Schedule::every(std::chrono::milliseconds(1));
  fast_schedule.max_cycles(300).handle_signals(false);
  crom::Loop fast_loop("fast", fast_schedule);
  fast_loop.add(
    node, [&](crom::Cycle &) {
      fast.begin_cycle();
      fast.set("fast", ++fast_steps);
      // A key made while the loops run, and one the two loops write (one owner, two views).
      fast.set("fast." + std::to_string(fast_steps % 7), fast_steps);
      fast.set("both", fast_steps);
      if (fast.has("slow")) {slow_seen_by_fast = fast.get<int>("slow");}
    }).cycle("rt");
  auto slow_schedule = crom::Schedule::every(std::chrono::milliseconds(3));
  slow_schedule.handle_signals(false);
  crom::Loop slow_loop("slow", slow_schedule);
  slow_loop.add(
    node, [&](crom::Cycle &) {
      slow.begin_cycle();
      slow.set("slow", ++slow_steps);
      slow.set("both", -slow_steps);
      if (slow.has("fast")) {fast_seen_by_slow = slow.get<int>("fast");}
      (void)slow.debug_string();
    }).cycle("slow");

  std::atomic<bool> done {false};
  int outside_steps = 0, fast_seen_outside = 0;
  std::string failure;
  std::thread somebody([&] {
      try {
        while (!done) {
          outside.begin_cycle();
          outside.set("outside", ++outside_steps);
          if (outside.has("fast")) {fast_seen_outside = outside.get<int>("fast");}
          (void)outside.debug_string();
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      } catch (const std::exception & e) {
        failure = e.what();
      }
    });
  crom::RunReports reports;
  std::string run_failure;
  try {
    reports = crom::run(node, {}, {&fast_loop, &slow_loop});
  } catch (const std::exception & e) {
    run_failure = e.what();
  }
  done = true;
  somebody.join();

  EXPECT_EQ(run_failure, "");
  EXPECT_EQ(failure, "");
  ASSERT_EQ(reports.loops.size(), 2u);
  EXPECT_EQ(reports.loops[0].whole.steps, 300u);
  EXPECT_EQ(fast_steps, 300) << "no step of a loop was refused the state";
  EXPECT_GT(slow_steps, 20);
  EXPECT_GT(slow_seen_by_fast, 20);
  EXPECT_GT(fast_seen_by_slow, 100);
  EXPECT_GT(outside_steps, 20);
  EXPECT_GT(fast_seen_outside, 100);
  outside.begin_cycle();
  EXPECT_EQ(outside.get<int>("fast"), 300);
  EXPECT_EQ(outside.changes("both"), static_cast<std::uint64_t>(fast_steps + slow_steps));
  EXPECT_EQ(outside.changes("fast.3"), 43u);
}

TEST(NavStateTest, TwoStatesShareNothing)
{
  NavState one, other;
  one.set("key", 1);
  EXPECT_FALSE(other.has("key"));
  other.set("key", std::string("text"));
  EXPECT_EQ(one.get<int>("key"), 1);
}

}  // namespace
