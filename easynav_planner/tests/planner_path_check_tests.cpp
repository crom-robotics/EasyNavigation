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
/// \brief PlannerNode checks the path its planner gives and publishes it on "/plan":
/// non-finite paths are emptied and reported, and a path that does not fit goes out empty.

#include <cmath>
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
#include "easynav_planner/PlannerNode.hpp"

using crom::diagnostic_msgs::msg::DiagnosticArray;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using easynav::testing::Parameters;

class PlannerPathCheckTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // The Dummy planner gives no path: the tests give it, as a planner would.
    node_ = std::make_unique<easynav::PlannerNode>(
      Parameters().set("planner_types", std::vector<std::string>{"dummy"})
      .set("dummy.plugin", "easynav_planner/DummyPlanner").arguments());
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  }

  static crom::nav_msgs::msg::Path make_path(const std::vector<double> & xs)
  {
    crom::nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (const double x : xs) {
      crom::geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = x;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }
    return path;
  }

  void give(const std::vector<double> & xs) {node_->give(make_path(xs));}

  // What the controllers read.
  std::optional<crom::nav_msgs::msg::Path> plan()
  {
    const auto * seen = plan_.get();
    return seen ? std::optional<crom::nav_msgs::msg::Path>(*seen) : std::nullopt;
  }

  // The last status of the path published on "/diagnostics", if any; counts how many came.
  std::optional<DiagnosticStatus> diagnostic()
  {
    diagnostics_.drain(
      [&](const DiagnosticArray & array, const crom::SampleInfo &) {
        for (const auto & status : array.status) {
          if (status.name == "path") {
            last_diagnostic_ = status;
            ++reports_;
          }
        }
      });
    return last_diagnostic_;
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<easynav::PlannerNode> node_;
  crom::Component controller_ {"controller_node", "/", Parameters().arguments()};
  crom::In<crom::nav_msgs::msg::Path> plan_ {controller_.connect_in<crom::nav_msgs::msg::Path>(
      "/plan")};
  crom::In<DiagnosticArray> diagnostics_ {controller_.connect_in<DiagnosticArray>("/diagnostics")};
  std::optional<DiagnosticStatus> last_diagnostic_;
  std::size_t reports_ {0};
};

TEST_F(PlannerPathCheckTest, AFinitePathIsPublishedAndNotReported)
{
  give({0.0, 1.0, 2.0});
  ASSERT_TRUE(plan());
  EXPECT_EQ(plan()->poses.size(), 3u);
  EXPECT_EQ(plan()->header.frame_id, "map");
  EXPECT_FALSE(diagnostic()) << "nothing to report until something goes wrong";
}

TEST_F(PlannerPathCheckTest, APathWithANanPoseGoesOutEmptyAndIsReported)
{
  easynav::testing::LogCapture log;
  give({0.0, std::nan(""), 2.0});
  ASSERT_TRUE(plan());
  EXPECT_TRUE(plan()->poses.empty()) << "nothing to follow: controllers stop";
  EXPECT_EQ(plan()->header.frame_id, "map");
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnostic()->hardware_id, "planner");
  EXPECT_EQ(log.count({"non-finite path"}, "ERROR"), 1u);
}

TEST_F(PlannerPathCheckTest, InfiniteOrientationsOrPositionsAreNotFiniteEither)
{
  auto bad = make_path({0.0, 1.0});
  bad.poses[1].pose.orientation.z = std::numeric_limits<double>::infinity();
  node_->give(bad);
  EXPECT_TRUE(plan()->poses.empty());

  bad = make_path({0.0, 1.0});
  bad.poses[0].pose.position.y = -std::numeric_limits<double>::infinity();
  node_->give(bad);
  EXPECT_TRUE(plan()->poses.empty());
}

TEST_F(PlannerPathCheckTest, AFinitePathAgainIsReportedOkOnce)
{
  give({std::nan("")});
  ASSERT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);

  give({0.0, 1.0});
  EXPECT_EQ(plan()->poses.size(), 2u);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);

  // Only changes are reported: each give is looked at before the next.
  const auto reports = reports_;
  for (const auto & xs : std::vector<std::vector<double>>{{0.0, 1.0}, {0.0, 2.0}}) {
    give(xs);
    diagnostic();
  }
  EXPECT_EQ(reports_, reports);
  for (int i = 0; i < 2; ++i) {
    give({std::nan("")});
    diagnostic();
  }
  EXPECT_EQ(reports_, reports + 1);
  EXPECT_EQ(last_diagnostic_->level, DiagnosticStatus::ERROR);
}

TEST_F(PlannerPathCheckTest, AnEmptyPathIsPublishedAndIsNotThePlannersFault)
{
  give({0.0, 1.0});
  give({});
  ASSERT_TRUE(plan());
  EXPECT_TRUE(plan()->poses.empty()) << "the previous path is not followed any more";
  EXPECT_FALSE(diagnostic()) << "an empty path is NoPathEvaluator's business";
}

TEST_F(PlannerPathCheckTest, APathThatDoesNotFitGoesOutEmptyNotStale)
{
  give({0.0, 1.0});
  ASSERT_EQ(plan()->poses.size(), 2u);

  // Some 76 bytes per pose: 80000 poses do not fit in the 4 MiB of /plan.
  std::vector<double> xs(80000);
  for (std::size_t i = 0; i < xs.size(); ++i) {
    xs[i] = 0.01 * static_cast<double>(i);
  }
  easynav::testing::LogCapture log;
  give(xs);
  ASSERT_TRUE(plan());
  EXPECT_TRUE(plan()->poses.empty()) << "the last path must not stay as if it were current";
  EXPECT_EQ(plan()->header.frame_id, "map");
  EXPECT_EQ(log.count({"not published on /plan", "controllers stop"}, "ERROR"), 1u);

  // A path that fits goes out again.
  give({0.0, 1.0, 2.0});
  EXPECT_EQ(plan()->poses.size(), 3u);
}

TEST_F(PlannerPathCheckTest, AMethodThatGivesNoPathPublishesNothing)
{
  easynav::testing::in_cycles(
    *node_, [&](crom::Cycle & cycle) {node_->cycle(cycle);}, 3);
  EXPECT_FALSE(plan()) << "the Dummy planner gives nothing";
}

TEST_F(PlannerPathCheckTest, NotConfiguredOrCleanedUpNothingIsPublished)
{
  give({0.0, 1.0});
  ASSERT_EQ(plan()->poses.size(), 2u);
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
  give({0.0});
  EXPECT_EQ(plan()->poses.size(), 2u) << "/plan is closed after cleanup";

  easynav::PlannerNode fresh(Parameters().arguments());
  fresh.give(make_path({0.0, 1.0, 2.0, 3.0}));
  EXPECT_EQ(plan()->poses.size(), 2u) << "/plan is opened when the node is configured";
}
