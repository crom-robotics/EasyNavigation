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
/// \brief PlannerNode checks the "path" its planner leaves in the navigation state: a path
/// that is not finite is replaced by an empty one and reported, there and on "/diagnostics".

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_planner/PlannerNode.hpp"

using crom::diagnostic_msgs::msg::DiagnosticArray;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using easynav::NavState;
using easynav::testing::Parameters;
using Path = crom::nav_msgs::msg::Path;

namespace
{

const char kPath[] = "path";
const char kDiagnostic[] = "diagnostics.path";
const char kRate[] = "diagnostics.dummy.rate";
const char kRtRate[] = "diagnostics.dummy.rt_rate";
const char kGroup[] = "diagnostics";
const double kNan = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

Path make_path(const std::vector<double> & xs)
{
  Path path;
  path.header.frame_id = "map";
  path.header.stamp.sec = 7;
  for (const double x : xs) {
    crom::geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

}  // namespace

// The node, the navigation state of a system, and who reads it. The planner is the Dummy
// one, which leaves no path, unless the test makes the node with another.
class PlannerPathCheckTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    make_node(
      Parameters().set("planner_types", std::vector<std::string>{"dummy"})
      .set("dummy.plugin", "easynav_planner/DummyPlanner"));
  }

  void make_node(const Parameters & parameters)
  {
    node_ = std::make_unique<easynav::PlannerNode>(parameters.arguments());
    node_->use_nav_state(state_);
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  }

  // The node with the planner of the tests, which leaves a path of 3 poses in each update.
  static Parameters with_path_planner()
  {
    return Parameters().set("planner_types", std::vector<std::string>{"mine"})
           .set("mine.plugin", "easynav_planner_tests/PathPlanner");
  }

  // Cycles of the node: the planner, and the check of what "path" has.
  void run(std::uint64_t times = 1)
  {
    easynav::testing::in_cycles(
      *node_, [&](crom::Cycle & cycle) {node_->cycle(cycle);}, times);
  }

  // A path left as a planner would (as "planner_node"), and a cycle that checks it.
  void give_path(const Path & path)
  {
    planner_.set(kPath, path);
    run();
  }

  void give(const std::vector<double> & xs) {give_path(make_path(xs));}

  // What a controller that starts a cycle now reads.
  const Path & path()
  {
    controller_.begin_cycle();
    return controller_.get<Path>(kPath);
  }

  std::optional<DiagnosticStatus> diagnostic()
  {
    controller_.begin_cycle();
    if (!controller_.has(kDiagnostic)) {return std::nullopt;}
    return controller_.get<DiagnosticStatus>(kDiagnostic);
  }

  // The last status of the path published on "/diagnostics", if any; counts how many came.
  std::optional<DiagnosticStatus> said()
  {
    diagnostics_.drain(
      [&](const DiagnosticArray & array, const crom::SampleInfo &) {
        for (const auto & status : array.status) {
          if (status.name == "path") {
            last_said_ = status;
            ++reports_;
          }
        }
      });
    return last_said_;
  }

  easynav::testing::Domain domain_;
  NavState state_;
  NavState planner_ {state_.view("planner_node")};
  NavState controller_ {state_.view("controller_node")};
  std::unique_ptr<easynav::PlannerNode> node_;
  crom::Component monitor_ {"monitor", "/", Parameters().arguments()};
  crom::In<DiagnosticArray> diagnostics_ {monitor_.connect_in<DiagnosticArray>("/diagnostics")};
  std::optional<DiagnosticStatus> last_said_;
  std::size_t reports_ {0};
};

// ─── Official cases ──────────────────────────────────────────────────────────────────────────

TEST_F(PlannerPathCheckTest, AFinitePathIsKeptAndNotReported)
{
  give({0.0, 1.0, 2.0});
  EXPECT_EQ(path().poses.size(), 3u);
  EXPECT_EQ(path().header.frame_id, "map");
  EXPECT_DOUBLE_EQ(path().poses[2].pose.position.x, 2.0);
  EXPECT_FALSE(diagnostic()) << "nothing to report until something goes wrong";
  // Its members, declared when it configured.
  EXPECT_EQ(
    state_.get_group_keys(kGroup), (std::vector<std::string>{kDiagnostic, kRtRate, kRate}));
  EXPECT_FALSE(said());
}

TEST_F(PlannerPathCheckTest, APathWithANanPoseIsDiscardedAndReported)
{
  easynav::testing::LogCapture log;
  give({0.0, kNan, 2.0});
  EXPECT_TRUE(path().poses.empty()) << "nothing to follow: controllers stop";
  EXPECT_EQ(path().header.frame_id, "map");
  EXPECT_EQ(path().header.stamp.sec, 7) << "the header of the path it was";
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->name, "path");
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnostic()->hardware_id, "planner");
  EXPECT_EQ(diagnostic()->message, "The planner produced a non-finite path: discarded");
  EXPECT_EQ(log.count({"non-finite path"}, "ERROR"), 1u);
}

TEST_F(PlannerPathCheckTest, InfiniteOrientationsAreNotFiniteEither)
{
  auto bad = make_path({0.0});
  bad.poses[0].pose.orientation.z = kInf;
  give_path(bad);
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(PlannerPathCheckTest, AFinitePathAgainIsReportedOkOnce)
{
  give({kNan});
  ASSERT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);

  give({0.0, 1.0});
  EXPECT_EQ(path().poses.size(), 2u);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic()->message, "Path finite");

  auto marked = diagnostic().value();
  marked.message = "marker";
  planner_.set(kDiagnostic, marked);
  run();
  give({0.0, 2.0});
  EXPECT_EQ(diagnostic()->message, "marker") << "only changes are reported";
}

TEST_F(PlannerPathCheckTest, AnEmptyPathIsNotThePlannersFault)
{
  give({});
  EXPECT_TRUE(path().poses.empty());
  EXPECT_FALSE(diagnostic()) << "an empty path is NoPathEvaluator's business";
  give({0.0, 1.0});
  give({});
  EXPECT_TRUE(path().poses.empty()) << "the previous path is not followed any more";
  EXPECT_FALSE(diagnostic());
  EXPECT_FALSE(said());
}

// ─── Every value that is not finite, wherever it is ──────────────────────────────────────────

TEST_F(PlannerPathCheckTest, EveryFieldOfEveryPoseIsChecked)
{
  using Pose = crom::geometry_msgs::msg::Pose;
  const std::vector<double & (*)(Pose &)> fields {
    [](Pose & p) -> double & {return p.position.x;},
    [](Pose & p) -> double & {return p.position.y;},
    [](Pose & p) -> double & {return p.position.z;},
    [](Pose & p) -> double & {return p.orientation.x;},
    [](Pose & p) -> double & {return p.orientation.y;},
    [](Pose & p) -> double & {return p.orientation.z;},
    [](Pose & p) -> double & {return p.orientation.w;}};
  const std::vector<double> xs {0.0, 1.0, 2.0, 3.0, 4.0};
  for (std::size_t field = 0; field < fields.size(); ++field) {
    for (const double value : {kNan, -kNan, kInf, -kInf}) {
      for (const std::size_t pose : {std::size_t{0}, std::size_t{2}, xs.size() - 1}) {
        auto bad = make_path(xs);
        fields[field](bad.poses[pose].pose) = value;
        give_path(bad);
        EXPECT_TRUE(path().poses.empty()) << "field " << field << " = " << value << ", pose " <<
          pose;
        EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR) << field;
        // And between two of them a good path, which is kept whole.
        give(xs);
        EXPECT_EQ(path().poses.size(), xs.size());
        EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK) << field;
      }
    }
  }
}

TEST_F(PlannerPathCheckTest, ValuesAtTheEdgeOfFiniteAreFinite)
{
  const double largest = std::numeric_limits<double>::max();
  const double smallest = std::numeric_limits<double>::denorm_min();
  auto path_at_the_edge = make_path({largest, -largest, smallest, -smallest, -0.0, 1e300});
  path_at_the_edge.poses[0].pose.orientation.w = -largest;
  path_at_the_edge.poses[1].pose.position.z = largest;
  give_path(path_at_the_edge);
  ASSERT_EQ(path().poses.size(), 6u);
  EXPECT_EQ(path().poses[0].pose.position.x, largest);
  EXPECT_EQ(path().poses[2].pose.position.x, smallest);
  EXPECT_FALSE(diagnostic());
}

TEST_F(PlannerPathCheckTest, WhatIsNotAPoseIsNotChecked)
{
  // Only the poses are followed: a stamp or a frame says nothing of whether it is finite.
  auto odd = make_path({0.0, 1.0});
  odd.header.frame_id = "";
  odd.header.stamp.sec = -1;
  odd.poses[1].header.frame_id = "nan";
  give_path(odd);
  EXPECT_EQ(path().poses.size(), 2u);
  EXPECT_FALSE(diagnostic());
}

TEST_F(PlannerPathCheckTest, OneBadPoseAmongManyDiscardsAllOfThem)
{
  std::vector<double> xs(5000);
  for (std::size_t i = 0; i < xs.size(); ++i) {
    xs[i] = 0.01 * static_cast<double>(i);
  }
  give(xs);
  EXPECT_EQ(path().poses.size(), xs.size());
  xs.back() = kNan;
  give(xs);
  EXPECT_TRUE(path().poses.empty());
  xs.back() = 1.0;
  xs.front() = -kInf;
  give(xs);
  EXPECT_TRUE(path().poses.empty());
  xs.front() = 0.0;
  give(xs);
  EXPECT_EQ(path().poses.size(), xs.size());
}

TEST_F(PlannerPathCheckTest, APathSetByPointerIsCheckedTheSame)
{
  const auto bad = std::make_shared<Path>(make_path({0.0, kInf}));
  planner_.set(kPath, bad);
  run();
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(bad->poses.size(), 2u) << "the object of the planner is not touched: a new value";
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);

  const std::shared_ptr<const Path> good = std::make_shared<Path>(make_path({0.0, 1.0}));
  planner_.set(kPath, good);
  run();
  EXPECT_EQ(controller_.get_ptr<Path>(kPath), good) << "a finite path is left as it is";
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
}

// ─── The diagnostic: in the navigation state and on the topic ────────────────────────────────

TEST_F(PlannerPathCheckTest, TheDiagnosticIsInTheGroupOfDiagnosticsOnce)
{
  give({kNan});
  EXPECT_TRUE(state_.has_group(kGroup));
  EXPECT_EQ(
    state_.get_group_keys(kGroup), (std::vector<std::string>{kDiagnostic, kRtRate, kRate}));
  for (int i = 0; i < 3; ++i) {
    give({0.0});
    give({kInf});
  }
  EXPECT_EQ(
    state_.get_group_keys(kGroup), (std::vector<std::string>{kDiagnostic, kRtRate, kRate}));
  controller_.begin_cycle();
  const auto statuses = controller_.get_group<DiagnosticStatus>(kGroup);
  ASSERT_EQ(statuses.size(), 2u) << "the real-time rate has no value: it never ran";
  EXPECT_EQ(statuses.front()->name, "path");
  EXPECT_EQ(statuses.front()->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    state_.keys_of<DiagnosticStatus>(), (std::vector<std::string>{kRate, kRtRate, kDiagnostic}));
}

TEST_F(PlannerPathCheckTest, TheDiagnosticsOfOtherNodesStayInTheGroup)
{
  NavState localizer = state_.view("localizer_node");
  DiagnosticStatus theirs;
  theirs.name = "robot_pose";
  localizer.set("diagnostics.robot_pose", theirs);
  localizer.add_to_group(kGroup, "diagnostics.robot_pose");
  give({kNan});
  EXPECT_EQ(
    state_.get_group_keys(kGroup),
    (std::vector<std::string>{kDiagnostic, kRtRate, kRate, "diagnostics.robot_pose"}));
  EXPECT_EQ(controller_.get<DiagnosticStatus>("diagnostics.robot_pose").name, "robot_pose");
  // And only the planner node says the one of the path.
  EXPECT_THROW(localizer.set(kDiagnostic, theirs), std::runtime_error);
}

TEST_F(PlannerPathCheckTest, TheDiagnosticGoesOutOnTheTopicToo)
{
  give({0.0, 1.0});
  EXPECT_FALSE(said()) << "nothing to report until something goes wrong";

  give({kNan});
  ASSERT_TRUE(said());
  EXPECT_EQ(said()->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(said()->hardware_id, "planner");
  EXPECT_EQ(said()->message, diagnostic()->message) << "the same status in both places";
  EXPECT_EQ(reports_, 1u);

  give({0.0, 1.0});
  EXPECT_EQ(said()->level, DiagnosticStatus::OK);
  EXPECT_EQ(said()->message, "Path finite");
  EXPECT_EQ(reports_, 2u);

  // Only changes are reported: each one is looked at before the next.
  for (const auto & xs : std::vector<std::vector<double>>{{0.0, 1.0}, {0.0, 2.0}, {}}) {
    give(xs);
    said();
  }
  EXPECT_EQ(reports_, 2u);
  for (int i = 0; i < 2; ++i) {
    give({kNan});
    said();
  }
  EXPECT_EQ(reports_, 3u);
  EXPECT_EQ(last_said_->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
}

TEST_F(PlannerPathCheckTest, EachBadPathIsDiscardedButOnlyTheFirstIsReported)
{
  easynav::testing::LogCapture log;
  for (int i = 0; i < 5; ++i) {
    give({0.0, kNan});
    EXPECT_TRUE(path().poses.empty()) << i;
  }
  EXPECT_EQ(log.count({"non-finite path"}, "ERROR"), 1u);
  said();
  EXPECT_EQ(reports_, 1u);
}

// ─── When nothing is checked ─────────────────────────────────────────────────────────────────

TEST_F(PlannerPathCheckTest, WithoutAPathThereIsNothingToCheck)
{
  run(3);
  EXPECT_FALSE(state_.has(kPath)) << "the Dummy planner leaves nothing";
  EXPECT_FALSE(diagnostic());
  EXPECT_FALSE(said());
}

TEST_F(PlannerPathCheckTest, WithoutAPlannerNothingIsChecked)
{
  // As official: the check follows the planner. Cleaned up, the node has none.
  give({0.0, 1.0});
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
  planner_.set(kPath, make_path({kNan}));
  EXPECT_EQ(path().poses.size(), 1u);
  EXPECT_FALSE(diagnostic());

  // Configured again, the first cycle finds it.
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  run();
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(said()->level, DiagnosticStatus::ERROR);
}

TEST_F(PlannerPathCheckTest, TheDiagnosticOutlivesACleanupAndAConfigureAgain)
{
  give({kNan});
  ASSERT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  EXPECT_TRUE(path().poses.empty());
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);

  // The node remembers what it said: the path that is finite again is reported.
  give({0.0, 1.0});
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  EXPECT_EQ(said()->level, DiagnosticStatus::OK);
}

// ─── With a planner that leaves the path itself ──────────────────────────────────────────────

TEST_F(PlannerPathCheckTest, ThePathOfAPluginIsCheckedInTheCycleItIsLeft)
{
  // Updates 3 and 4 leave a path with a NaN; by value and by pointer.
  for (const bool by_pointer : {false, true}) {
    state_ = NavState();
    planner_ = state_.view("planner_node");
    controller_ = state_.view("controller_node");
    make_node(
      with_path_planner().set("mine.by_pointer", by_pointer).set("mine.bad_from", 3)
      .set("mine.bad_until", 4).set("mine.bad_pose", 1).set("mine.bad_field", "orientation.y"));
    run(2);
    EXPECT_EQ(path().poses.size(), 3u) << by_pointer;
    EXPECT_FALSE(diagnostic()) << by_pointer;

    crom::Time now;
    easynav::testing::in_cycles(
      *node_, [&](crom::Cycle & cycle) {
        now = cycle.now();
        node_->cycle(cycle);
      });
    EXPECT_TRUE(path().poses.empty()) << by_pointer;
    EXPECT_EQ(path().header.frame_id, "map");
    EXPECT_EQ(easynav::to_time(path().header.stamp), now) << "the stamp of the path it was";
    ASSERT_TRUE(diagnostic());
    EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR) << by_pointer;
    // The view of the node has what it left, not what the plugin did.
    EXPECT_TRUE(node_->nav_state().main().get<Path>(kPath).poses.empty()) << by_pointer;

    run();
    EXPECT_TRUE(path().poses.empty()) << by_pointer;
    EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR) << by_pointer;

    run();
    ASSERT_EQ(path().poses.size(), 3u) << by_pointer;
    EXPECT_DOUBLE_EQ(path().poses[0].pose.position.x, 5.0) << by_pointer;
    EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK) << by_pointer;
  }
}

TEST_F(PlannerPathCheckTest, EveryFieldAPluginLeavesNotFiniteIsFound)
{
  for (const char * field :
    {"position.x", "position.y", "position.z", "orientation.x", "orientation.y",
      "orientation.z", "orientation.w"})
  {
    for (const char * value : {"nan", "inf", "-inf"}) {
      state_ = NavState();
      controller_ = state_.view("controller_node");
      make_node(
        with_path_planner().set("mine.bad_from", 2).set("mine.bad_pose", 2)
        .set("mine.bad_field", field).set("mine.bad_value", value));
      run();
      EXPECT_EQ(path().poses.size(), 3u) << field << " " << value;
      run(3);
      EXPECT_TRUE(path().poses.empty()) << field << " " << value;
      EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR) << field << " " << value;
    }
  }
}

TEST_F(PlannerPathCheckTest, AReaderNeverFindsTheBadPathOnceTheCycleEnded)
{
  state_ = NavState();
  controller_ = state_.view("controller_node");
  make_node(with_path_planner().set("mine.bad_from", 1).set("mine.poses", 50));
  for (int cycle = 0; cycle < 20; ++cycle) {
    run();
    const Path & seen = path();
    EXPECT_TRUE(seen.poses.empty()) << cycle;
    EXPECT_EQ(seen.header.frame_id, "map") << cycle;
  }
  said();
  EXPECT_EQ(reports_, 1u) << "said once";
}

TEST_F(PlannerPathCheckTest, AfterABadPathAPlannerThatLeavesNothingIsNotInError)
{
  // As official: what is checked is what "path" has, and the empty path left is finite.
  state_ = NavState();
  controller_ = state_.view("controller_node");
  make_node(
    with_path_planner().set("mine.bad_from", 2).set("mine.quiet_from", 3));
  run(2);
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  run();
  EXPECT_TRUE(path().poses.empty()) << "nothing to follow all the same";
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
}
