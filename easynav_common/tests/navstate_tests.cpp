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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <set>
#include <sstream>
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

// The keys of debug_string(), in the order it gives them ("key = ..." lines).
std::vector<std::string> debug_keys(const NavState & state)
{
  std::vector<std::string> keys;
  std::istringstream lines(state.debug_string());
  std::string line;
  while (std::getline(lines, line)) {
    const auto sep = line.find(" = ");
    if (sep != std::string::npos) {
      keys.push_back(line.substr(0, sep));
    }
  }
  return keys;
}

// A value of several parts, as a pose.
struct Pose
{
  double x {0.0};
  double w {1.0};
};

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
  // Who is about to set a key may ask first: also of one nobody set, or one that is open.
  EXPECT_TRUE(planner.can_set("path"));
  EXPECT_FALSE(controller.can_set("path"));
  EXPECT_TRUE(controller.can_set("cmd_vel"));
  planner.allow_any_writer("shared");
  planner.set("shared", 1);
  EXPECT_TRUE(controller.can_set("shared"));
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
  // A key made by its first value, by copy or by pointer; not the following ones.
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
  // Adding what is there already changes nothing: who reads the keys looks them up again only
  // when they change (in a real-time step, looking them up allocates).
  writer.add_to_group("numbers", "b");
  writer.add_to_group("numbers", "a");
  EXPECT_FALSE(changed());
  writer.add_to_group("others", "c");
  EXPECT_TRUE(changed());
  writer.set_group("numbers", {});
  EXPECT_TRUE(changed());
  // The same number for every view of the state, and its own for another state.
  EXPECT_EQ(state.keys_version(), writer.keys_version());
  EXPECT_EQ(NavState().keys_version(), 0u);
}

TEST(NavStateTest, ADeclaredKeyHasNoValueYetAndItsFirstValueChangesNoVersion)
{
  NavState state;
  NavState writer = state.view("writer");
  NavState reader = state.view("reader");
  writer.declare<int>("count");
  const std::uint64_t declared = reader.keys_version();
  EXPECT_GT(declared, 0u) << "made by the declaration";
  EXPECT_FALSE(reader.has("count"));
  EXPECT_EQ(reader.changes("count"), 0u);
  EXPECT_THROW((void)reader.get<int>("count"), std::runtime_error);
  EXPECT_EQ(reader.keys_of<int>(), (std::vector<std::string>{"count"})) << "with no value yet";
  EXPECT_TRUE(reader.can_set("other"));
  EXPECT_FALSE(reader.can_set("count")) << "it has a writer: who declared it";
  // Declared again by its writer, nothing; the first value, no new key.
  writer.declare<int>("count");
  writer.set("count", 7);
  EXPECT_EQ(reader.keys_version(), declared);
  reader.begin_cycle();
  ASSERT_TRUE(reader.has("count"));
  EXPECT_EQ(reader.get<int>("count"), 7);
}

TEST(NavStateTest, ADeclarationOfAnotherTypeOrByAnotherWriterIsRefused)
{
  NavState state;
  NavState writer = state.view("writer");
  NavState other = state.view("other");
  writer.declare<int>("count");
  const std::uint64_t version = state.keys_version();
  const std::string type = thrown_by([&] {writer.declare<double>("count");});
  EXPECT_NE(type.find("Type mismatch"), std::string::npos) << type;
  const std::string owner = thrown_by([&] {other.declare<int>("count");});
  EXPECT_NE(owner.find("Another writer"), std::string::npos) << owner;
  EXPECT_THROW(other.set("count", 1), std::runtime_error);
  EXPECT_EQ(state.keys_version(), version) << "nothing made";
  // An open key is declared by anybody, of its type.
  writer.declare<int>("order");
  writer.allow_any_writer("order");
  EXPECT_NO_THROW(other.declare<int>("order"));
  EXPECT_THROW(other.declare<bool>("order"), std::runtime_error);
  other.set("order", 3);
  EXPECT_EQ(state.get<int>("order"), 3);
}

TEST(NavStateTest, SealedAKeyNobodyDeclaredIsMadeLateAndToldOnce)
{
  NavState state;
  NavState writer = state.view("writer");
  writer.declare<int>("declared");
  writer.set("before", 1);
  state.seal(true);
  EXPECT_TRUE(state.take_keys_made_late().empty()) << "made before the seal";
  writer.set("declared", 2);
  writer.set("declared", 3);
  EXPECT_TRUE(state.take_keys_made_late().empty()) << "declared: no key made";
  const std::uint64_t version = state.keys_version();
  writer.set("late", 1.5);
  writer.set("late", 2.5);
  writer.set("later", std::make_shared<int>(4));
  EXPECT_GT(state.keys_version(), version);
  EXPECT_EQ(state.take_keys_made_late(), (std::vector<std::string>{"late", "later"}));
  EXPECT_TRUE(state.take_keys_made_late().empty()) << "told once";
  // A refused set makes nothing either.
  EXPECT_THROW(writer.set("late", 1), std::runtime_error);
  EXPECT_TRUE(state.take_keys_made_late().empty());
  // Configured again: what they declare then is not late, and neither what was before.
  writer.set("again", 1);
  state.seal(false);
  EXPECT_TRUE(state.take_keys_made_late().empty()) << "forgotten by a new configuration";
  writer.set("while_configuring", 1);
  writer.declare<int>("declared_again");
  state.seal(true);
  EXPECT_TRUE(state.take_keys_made_late().empty());
}

TEST(NavStateTest, ADeclaredKeyIsMadeOnceWhoeverDeclaresItAtTheSameTime)
{
  NavState state;
  constexpr int kThreads = 8;
  std::vector<std::thread> threads;
  std::atomic<int> refused {0};
  for (int i = 0; i < kThreads; ++i) {
    threads.emplace_back(
      [&state, &refused, i] {
        // Two writers: all of one of them are taken, all of the other refused.
        NavState view = state.view(i % 2 == 0 ? "even" : "odd");
        try {
          view.declare<int>("shared");
        } catch (const std::runtime_error &) {
          ++refused;
        }
      });
  }
  for (auto & thread : threads) {
    thread.join();
  }
  EXPECT_EQ(refused.load(), kThreads / 2);
  EXPECT_EQ(state.keys_of<int>(), (std::vector<std::string>{"shared"}));
  EXPECT_EQ(state.keys_version(), 1u) << "made once";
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
  crom::Activity fast_loop("fast", fast_schedule);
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
  crom::Activity slow_loop("slow", slow_schedule);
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
    reports = crom::run(node, fast_loop, slow_loop);
  } catch (const std::exception & e) {
    run_failure = e.what();
  }
  done = true;
  somebody.join();

  EXPECT_EQ(run_failure, "");
  EXPECT_EQ(failure, "");
  ASSERT_EQ(reports.chains.size(), 2u);
  EXPECT_EQ(reports.chains[0].whole.steps, 300u);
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

// ─── The cases of official EasyNav, with their names ─────────────────────────────────────────

TEST(NavStateStressTest, ConcurrentMultiKeyReadWrite)
{
  // Three keys of a node written from three threads at once (its cycles: one owner, a view
  // each) while three others read them.
  NavState state;
  std::atomic<bool> start {false};
  {
    NavState first = state.view("node");
    first.set("int_key", 0);
    first.set("double_key", 0.0);
    first.set("pose_key", Pose());
  }
  constexpr int kRounds = 10000;
  std::atomic<int> wrong {0}, failures {0};
  const auto writer = [&] {
      NavState mine = state.view("node");
      while (!start.load()) {std::this_thread::yield();}
      try {
        for (int i = 0; i < kRounds; ++i) {
          mine.set("int_key", i);
          mine.set("double_key", static_cast<double>(i) / 2.0);
          mine.set("pose_key", Pose{static_cast<double>(i), 1.0});
        }
      } catch (const std::exception &) {
        ++failures;
      }
    };
  const auto reader = [&] {
      NavState mine = state.view("reader");
      while (!start.load()) {std::this_thread::yield();}
      try {
        for (int i = 0; i < kRounds; ++i) {
          mine.begin_cycle();
          const int vi = mine.get<int>("int_key");
          const double vd = mine.get<double>("double_key");
          const Pose vp = mine.get<Pose>("pose_key");
          if (vi < 0 || vi >= kRounds || vd < 0.0 || vp.w != 1.0 || vp.x < 0.0) {++wrong;}
        }
      } catch (const std::exception &) {
        ++failures;
      }
    };
  std::vector<std::thread> threads;
  for (int i = 0; i < 3; ++i) {
    threads.emplace_back(writer);
    threads.emplace_back(reader);
  }
  start.store(true);
  for (auto & thread : threads) {
    thread.join();
  }
  EXPECT_EQ(wrong, 0);
  EXPECT_EQ(failures, 0);
  // Every set counted, and the last value of each key is the last of some writer.
  EXPECT_EQ(state.changes("int_key"), 1u + 3u * kRounds);
  EXPECT_EQ(state.changes("pose_key"), 1u + 3u * kRounds);
  EXPECT_EQ(state.get<int>("int_key"), kRounds - 1);
  EXPECT_DOUBLE_EQ(state.get<double>("double_key"), (kRounds - 1) / 2.0);
  EXPECT_DOUBLE_EQ(state.get<Pose>("pose_key").x, kRounds - 1.0);
}

TEST(NavStateTest, VectorStringPrinterEmptyVector)
{
  NavState state;
  state.set("keys", std::vector<std::string>{});
  EXPECT_EQ(state.debug_string(), "keys = 0 []\n");
}

TEST(NavStateTest, VectorStringPrinterSingleElement)
{
  NavState state;
  state.set("keys", std::vector<std::string>{"sensor_a"});
  EXPECT_EQ(state.debug_string(), "keys = 1 [sensor_a]\n");
}

TEST(NavStateTest, VectorStringPrinterMultipleElements)
{
  NavState state;
  state.set("keys", std::vector<std::string>{"sensor_a", "sensor_b", "sensor_c"});
  EXPECT_EQ(state.debug_string(), "keys = 3 [sensor_a, sensor_b, sensor_c]\n");
}

TEST(NavStateTest, DebugStringSortsKeysWithCommonPrefixes)
{
  NavState state;
  for (const auto & key : {"map.b", "map", "map.a", "map_time", "Z", "a10", "a2"}) {
    state.set(key, 0);
  }
  EXPECT_EQ(
    debug_keys(state),
    std::vector<std::string>({"Z", "a10", "a2", "map", "map.a", "map.b", "map_time"}));
  // Whatever the order they were set in.
  NavState other;
  for (const auto & key : {"map_time", "a2", "a10", "Z", "map.a", "map", "map.b"}) {
    other.set(key, 0);
  }
  EXPECT_EQ(debug_keys(other), debug_keys(state));
}

TEST(NavStateTest, DebugStringIsSafeWhileOtherThreadsWrite)
{
  // The loops write (new keys and new values) while somebody dumps the state: a view each.
  NavState state;
  std::atomic<bool> stop {false};
  std::string failure;
  std::thread writer([&] {
      NavState mine = state.view("writer");
      try {
        for (int i = 0; !stop.load(); ++i) {
          mine.set("key_" + std::to_string(i % 50), i);
          mine.set("counter", i);
        }
      } catch (const std::exception & e) {
        failure = e.what();
      }
    });

  NavState dumper = state.view("dumper");
  int dumps = 0;
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
  while (std::chrono::steady_clock::now() < end || dumps < 10) {
    dumper.begin_cycle();
    std::string text;
    ASSERT_NO_THROW(text = dumper.debug_string());
    // Whole lines, sorted, at every moment.
    const auto keys = debug_keys(dumper);
    ASSERT_TRUE(std::is_sorted(keys.begin(), keys.end()));
    ASSERT_TRUE(text.empty() || text.back() == '\n');
    ++dumps;
  }
  stop = true;
  writer.join();

  EXPECT_EQ(failure, "");
  EXPECT_GT(dumps, 0);
  dumper.begin_cycle();
  const auto keys = debug_keys(dumper);
  EXPECT_EQ(keys.size(), 51u);
  EXPECT_TRUE(std::is_sorted(keys.begin(), keys.end()));
  EXPECT_EQ(std::set<std::string>(keys.begin(), keys.end()).size(), 51u) << "each key once";
}

TEST(NavStateTest, SetGroupIsVisibleInDebugString)
{
  NavState state;
  state.set_group("points", {"lidar_front", "lidar_back"});
  // As official: the group is a line with the list of its keys, whether they have a value.
  EXPECT_EQ(state.debug_string(), "points = 2 [lidar_front, lidar_back]\n");
  // Among the keys, sorted; grown and set again, what it has now.
  state.set("lidar_front", 1);
  state.set("zone", std::string("a"));
  state.add_to_group("points", "camera");
  state.add_to_group("diagnostics", "diagnostics.sensors");
  EXPECT_EQ(
    state.debug_string(),
    "diagnostics = 1 [diagnostics.sensors]\nlidar_front = 1\n"
    "points = 3 [lidar_front, lidar_back, camera]\nzone = a\n");
  state.set_group("points", {});
  EXPECT_NE(state.debug_string().find("points = 0 []\n"), std::string::npos);
  // For every view of the state; a key named as a group is a line of its own, before it.
  NavState other = state.view("other");
  other.set("points", 7);
  EXPECT_EQ(
    other.debug_string(),
    "diagnostics = 1 [diagnostics.sensors]\nlidar_front = 1\npoints = 7\npoints = 0 []\n"
    "zone = a\n");
}

TEST(NavStateTest, GetGroupKeysSupportsIncrementalGrowth)
{
  NavState state;
  state.set_group("diagnostics", {"planner"});
  auto keys = state.get_group_keys("diagnostics");
  keys.push_back("controller");
  state.set_group("diagnostics", keys);
  EXPECT_EQ(
    state.get_group_keys("diagnostics"), std::vector<std::string>({"planner", "controller"}));
  // Set again with fewer, or none: what the last one said, and still a group.
  state.set_group("diagnostics", {"controller"});
  EXPECT_EQ(state.get_group_keys("diagnostics"), std::vector<std::string>({"controller"}));
  state.set_group("diagnostics", {});
  EXPECT_TRUE(state.get_group_keys("diagnostics").empty());
  EXPECT_TRUE(state.has_group("diagnostics"));
}

TEST(NavStateTest, AddToGroupFromSeveralThreadsLosesNoMember)
{
  // E.g. the two cycles of several nodes leaving their diagnostics: a view each.
  NavState state;
  constexpr int kPerThread = 200;
  const auto add = [&state](const std::string & prefix) {
      NavState mine = state.view(prefix);
      for (int i = 0; i < kPerThread; ++i) {
        mine.add_to_group("diagnostics", prefix + std::to_string(i));
        mine.add_to_group("diagnostics", prefix + std::to_string(i));  // Once all the same.
      }
    };
  std::thread a(add, "a"), b(add, "b"), c(add, "c");
  a.join();
  b.join();
  c.join();
  const auto members = state.get_group_keys("diagnostics");
  EXPECT_EQ(members.size(), 3u * kPerThread);
  EXPECT_EQ(std::set<std::string>(members.begin(), members.end()).size(), 3u * kPerThread);
  // Each thread's own, in the order it added them.
  for (const char * prefix : {"a", "b", "c"}) {
    int next = 0;
    for (const std::string & member : members) {
      if (member.rfind(prefix, 0) == 0) {
        EXPECT_EQ(member, prefix + std::to_string(next++));
      }
    }
    EXPECT_EQ(next, kPerThread) << prefix;
  }
}

TEST(NavStateTest, GetByTypeExcludesOtherTypes)
{
  // In the port: the keys of a type (get_by_type() of easynav_sensors gives their values).
  NavState state;
  state.set("x", 42);
  state.set("label", std::string("hello"));
  state.set("ratio", 3.14);
  state.set_group("numbers", {"x", "ratio"});
  EXPECT_EQ(state.keys_of<int>(), (std::vector<std::string>{"x"}));
  EXPECT_EQ(state.keys_of<std::string>(), (std::vector<std::string>{"label"}));
  EXPECT_EQ(state.keys_of<double>(), (std::vector<std::string>{"ratio"}));
  EXPECT_TRUE(state.keys_of<float>().empty());
  EXPECT_TRUE(state.keys_of<std::vector<std::string>>().empty()) << "a group is no value";
}

TEST(NavStateTest, GetByTypeEmptyStateReturnsEmpty)
{
  NavState state;
  EXPECT_TRUE(state.keys_of<double>().empty());
  EXPECT_TRUE(state.view("reader").keys_of<int>().empty());
}

TEST(NavStateTest, GetSafeDoesNotAliasInternalStorage)
{
  NavState state;
  state.set("pose", Pose{1.0, 1.0});
  const Pose safe_copy = state.get_safe<Pose>("pose");
  EXPECT_NE(&safe_copy, &state.get<Pose>("pose"));
  // Nor the object the key was set to by pointer.
  const auto object = std::make_shared<Pose>(Pose{2.0, 1.0});
  state.set("pose_by_pointer", object);
  const Pose other_copy = state.get_safe<Pose>("pose_by_pointer");
  EXPECT_NE(&other_copy, object.get());
  EXPECT_DOUBLE_EQ(other_copy.x, 2.0);
}

TEST(NavStateTest, GetSafeCopyIsUnaffectedByLaterSet)
{
  NavState state;
  state.set("pose", Pose{1.0, 1.0});
  const Pose snapshot = state.get_safe<Pose>("pose");
  state.set("pose", Pose{999.0, 1.0});
  EXPECT_DOUBLE_EQ(snapshot.x, 1.0);
  EXPECT_DOUBLE_EQ(state.get_safe<Pose>("pose").x, 999.0);
  // Whoever writes it, and however often: the copy is of nobody else.
  NavState reader = state.view("reader");
  const Pose kept = reader.get_safe<Pose>("pose");
  for (int i = 0; i < 20; ++i) {
    state.set("pose", Pose{static_cast<double>(i), 1.0});
    reader.begin_cycle();
  }
  EXPECT_DOUBLE_EQ(kept.x, 999.0);
  EXPECT_DOUBLE_EQ(reader.get_safe<Pose>("pose").x, 19.0);
}

TEST(NavStateTest, GetSafeMutatingReturnedCopyDoesNotAffectInternalState)
{
  NavState state;
  state.set("count", 10);
  int copy = state.get_safe<int>("count");
  copy = 12345;
  EXPECT_EQ(copy, 12345);
  EXPECT_EQ(state.get_safe<int>("count"), 10);
  EXPECT_EQ(state.get<int>("count"), 10);
  auto list = state.view("reader").get_safe<int>("count");
  ++list;
  EXPECT_EQ(state.view("reader").get<int>("count"), 10);
}

TEST(NavStateTest, GetSafeWorksWithVectorType)
{
  NavState state;
  std::vector<Pose> poses(3);
  poses[1].x = 1.0;
  poses[2].x = 2.0;
  state.set("path", poses);
  auto copy = state.get_safe<std::vector<Pose>>("path");
  ASSERT_EQ(copy.size(), 3u);
  EXPECT_DOUBLE_EQ(copy[0].x, 0.0);
  EXPECT_DOUBLE_EQ(copy[1].x, 1.0);
  EXPECT_DOUBLE_EQ(copy[2].x, 2.0);
  // Room of its own: changing it changes nothing of the state.
  EXPECT_NE(copy.data(), state.get<std::vector<Pose>>("path").data());
  copy[1].x = 50.0;
  copy.clear();
  ASSERT_EQ(state.get<std::vector<Pose>>("path").size(), 3u);
  EXPECT_DOUBLE_EQ(state.get<std::vector<Pose>>("path")[1].x, 1.0);
}


// A value whose copy throws when asked: a set() that fails in the middle of a write.
struct Fragile
{
  static inline bool fail = false;
  int value {0};
  Fragile() = default;
  explicit Fragile(int v)
  : value(v) {}
  Fragile(const Fragile & other)
  : value(other.value)
  {
    if (fail) {throw std::runtime_error("copy failed");}
  }
  Fragile & operator=(const Fragile & other)
  {
    if (fail) {throw std::runtime_error("copy failed");}
    value = other.value;
    return *this;
  }
};

// A write that throws leaves the lock of its key poisoned (CROM D-168): the next write
// recovers it, as every write rewrites the whole value, and nothing is lost but that value.
TEST(NavStateTest, AWriteThatFailedInTheMiddleIsRecoveredByTheNext)
{
  NavState state;
  NavState writer = state.view("writer");
  NavState reader = state.view("reader");
  writer.set("fragile", Fragile(1));
  writer.set("fragile", Fragile(2));
  Fragile::fail = true;
  EXPECT_THROW(writer.set("fragile", Fragile(3)), std::runtime_error);
  Fragile::fail = false;
  reader.begin_cycle();
  EXPECT_EQ(reader.get<Fragile>("fragile").value, 2) << "the one that failed was not published";
  EXPECT_NO_THROW(writer.set("fragile", Fragile(4)));
  reader.begin_cycle();
  EXPECT_EQ(reader.get<Fragile>("fragile").value, 4);
  EXPECT_EQ(reader.changes("fragile"), 3u);
  // And again, as many times as it happens.
  Fragile::fail = true;
  EXPECT_THROW(writer.set("fragile", Fragile(5)), std::runtime_error);
  Fragile::fail = false;
  writer.set("fragile", Fragile(6));
  reader.begin_cycle();
  EXPECT_EQ(reader.get<Fragile>("fragile").value, 6);
  // The index of the keys goes on too.
  writer.set("other", 7);
  EXPECT_EQ(reader.keys_of<int>(), (std::vector<std::string>{"other"}));
}

}  // namespace
