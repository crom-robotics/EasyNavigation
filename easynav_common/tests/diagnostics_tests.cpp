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
/// \brief What one writer says on "diagnostics": all its statuses, when one changes and again
/// every so often.

#include <chrono>
#include <map>
#include <string>

#include "gtest/gtest.h"

#include "crom/crom.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/testing/Domain.hpp"

using easynav::Diagnostics;
using easynav::testing::Parameters;
using Array = crom::diagnostic_msgs::msg::DiagnosticArray;
using Status = crom::diagnostic_msgs::msg::DiagnosticStatus;
using std::chrono::milliseconds;
using std::chrono::seconds;

namespace
{

crom::Time at(double s) {return crom::Time() + crom::Duration::from_seconds(s);}

class DiagnosticsTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
  crom::Component node_ {"sensors_node", "/robot1", Parameters().arguments()};
  crom::Component outside_ {"outside", "/", Parameters().arguments()};
  crom::In<Array> in_ {outside_.connect_in<Array>("/robot1/diagnostics")};
};

}  // namespace

TEST_F(DiagnosticsTest, NothingIsSentBeforeTheFirstStatus)
{
  Diagnostics diagnostics(node_);
  EXPECT_FALSE(diagnostics.publish(at(1.0)));
  EXPECT_FALSE(diagnostics.publish(at(100.0)));
  EXPECT_EQ(in_.get(), nullptr);
  EXPECT_EQ(diagnostics.size(), 0u);
}

TEST_F(DiagnosticsTest, AStatusIsSentWithItsPartsInTheNamespaceOfItsComponent)
{
  Diagnostics diagnostics(node_);
  EXPECT_TRUE(
    diagnostics.report(
      "sensors", Status::WARN, "No data from: laser", "sensors_node",
      {{"stale", "laser"}, {"no_data", ""}}));
  EXPECT_TRUE(diagnostics.publish(at(12.5)));
  const Array * array = in_.get();
  ASSERT_NE(array, nullptr);
  EXPECT_EQ(easynav::to_time(array->header.stamp), at(12.5));
  ASSERT_EQ(array->status.size(), 1u);
  const auto & status = array->status[0];
  EXPECT_EQ(status.name, "sensors");
  EXPECT_EQ(status.level, Status::WARN);
  EXPECT_EQ(status.message, "No data from: laser");
  EXPECT_EQ(status.hardware_id, "sensors_node");
  ASSERT_EQ(status.values.size(), 2u);
  // By key: a map.
  EXPECT_EQ(status.values[0].key, "no_data");
  EXPECT_EQ(status.values[0].value, "");
  EXPECT_EQ(status.values[1].key, "stale");
  EXPECT_EQ(status.values[1].value, "laser");
}

TEST_F(DiagnosticsTest, EveryStatusOfTheWriterGoesInEachMessageByName)
{
  Diagnostics diagnostics(node_);
  diagnostics.report("b", Status::OK, "fine");
  diagnostics.report("a", Status::ERROR, "broken");
  ASSERT_TRUE(diagnostics.publish(at(1.0)));
  ASSERT_EQ(in_.get()->status.size(), 2u);
  // One changes: the message still says both.
  EXPECT_TRUE(diagnostics.report("b", Status::WARN, "so so"));
  ASSERT_TRUE(diagnostics.publish(at(1.1)));
  const Array * array = in_.get();
  ASSERT_EQ(array->status.size(), 2u);
  EXPECT_EQ(array->status[0].name, "a");
  EXPECT_EQ(array->status[0].level, Status::ERROR);
  EXPECT_EQ(array->status[1].name, "b");
  EXPECT_EQ(array->status[1].level, Status::WARN);
  EXPECT_EQ(array->status[1].message, "so so");
  EXPECT_EQ(diagnostics.size(), 2u);
}

TEST_F(DiagnosticsTest, TheSameStatusAgainIsNoChange)
{
  Diagnostics diagnostics(node_);
  EXPECT_TRUE(diagnostics.report("a", Status::OK, "fine", "hw", {{"k", "v"}}));
  ASSERT_TRUE(diagnostics.publish(at(1.0)));
  (void)in_.get();
  EXPECT_FALSE(diagnostics.report("a", Status::OK, "fine", "hw", {{"k", "v"}}));
  EXPECT_FALSE(diagnostics.publish(at(1.5)));
  EXPECT_FALSE(in_.updated());
  // Each part counts: level, message, hardware and every value.
  EXPECT_TRUE(diagnostics.report("a", Status::WARN, "fine", "hw", {{"k", "v"}}));
  EXPECT_TRUE(diagnostics.report("a", Status::WARN, "other", "hw", {{"k", "v"}}));
  EXPECT_TRUE(diagnostics.report("a", Status::WARN, "other", "hw2", {{"k", "v"}}));
  EXPECT_TRUE(diagnostics.report("a", Status::WARN, "other", "hw2", {{"k", "w"}}));
  EXPECT_TRUE(diagnostics.report("a", Status::WARN, "other", "hw2", {{"j", "w"}}));
  EXPECT_TRUE(diagnostics.report("a", Status::WARN, "other", "hw2", {{"j", "w"}, {"k", "v"}}));
  EXPECT_TRUE(diagnostics.report("a", Status::WARN, "other", "hw2"));
  EXPECT_FALSE(diagnostics.report("a", Status::WARN, "other", "hw2"));
  EXPECT_TRUE(diagnostics.publish(at(1.6)));
  EXPECT_TRUE(in_.updated());
}

TEST_F(DiagnosticsTest, EverythingIsSentAgainEverySoOftenForWhoArrivesLater)
{
  Diagnostics diagnostics(node_, seconds(1));
  diagnostics.report("a", Status::OK, "fine");
  EXPECT_TRUE(diagnostics.publish(at(10.0)));
  (void)in_.get();
  EXPECT_FALSE(diagnostics.publish(at(10.5)));
  EXPECT_FALSE(diagnostics.publish(at(10.999)));
  EXPECT_FALSE(in_.updated());
  // At the period, not after it.
  EXPECT_TRUE(diagnostics.publish(at(11.0)));
  ASSERT_TRUE(in_.updated());
  EXPECT_EQ(easynav::to_time(in_.get()->header.stamp), at(11.0));
  // Counted from the last time it sent, whatever the reason.
  diagnostics.report("a", Status::WARN, "changed");
  EXPECT_TRUE(diagnostics.publish(at(11.4)));
  EXPECT_FALSE(diagnostics.publish(at(12.0)));
  EXPECT_TRUE(diagnostics.publish(at(12.4)));
}

TEST_F(DiagnosticsTest, TheRepeatPeriodIsTheOneGiven)
{
  Diagnostics diagnostics(node_, milliseconds(100));
  diagnostics.report("a", Status::OK, "fine");
  EXPECT_TRUE(diagnostics.publish(at(1.0)));
  EXPECT_FALSE(diagnostics.publish(at(1.05)));
  EXPECT_TRUE(diagnostics.publish(at(1.1)));
}

TEST_F(DiagnosticsTest, WhenTimeGoesBackWhatWasTimedIsForgotten)
{
  Diagnostics diagnostics(node_, seconds(1));
  diagnostics.report("a", Status::OK, "fine");
  EXPECT_TRUE(diagnostics.publish(at(100.0)));
  // A simulation that starts again: it does not wait a hundred seconds to repeat.
  EXPECT_TRUE(diagnostics.publish(at(0.5)));
  EXPECT_FALSE(diagnostics.publish(at(1.0)));
  EXPECT_TRUE(diagnostics.publish(at(1.5)));
}

TEST_F(DiagnosticsTest, AStatusTakenBackIsNotSaidAnyMore)
{
  Diagnostics diagnostics(node_);
  diagnostics.report("a", Status::OK, "fine");
  diagnostics.report("b", Status::OK, "fine");
  ASSERT_TRUE(diagnostics.publish(at(1.0)));
  EXPECT_FALSE(diagnostics.remove("never"));
  EXPECT_FALSE(diagnostics.publish(at(1.1)));
  EXPECT_TRUE(diagnostics.remove("a"));
  EXPECT_EQ(diagnostics.find("a"), nullptr);
  ASSERT_TRUE(diagnostics.publish(at(1.2)));
  ASSERT_EQ(in_.get()->status.size(), 1u);
  EXPECT_EQ(in_.get()->status[0].name, "b");
  // The last one too: an empty message says the writer has nothing left to say.
  EXPECT_TRUE(diagnostics.remove("b"));
  ASSERT_TRUE(diagnostics.publish(at(1.3)));
  EXPECT_TRUE(in_.get()->status.empty());
  // And then it keeps quiet.
  EXPECT_FALSE(diagnostics.publish(at(50.0)));
}

TEST_F(DiagnosticsTest, WhatIsSaidUnderANameCanBeAsked)
{
  Diagnostics diagnostics(node_);
  EXPECT_EQ(diagnostics.find("a"), nullptr);
  diagnostics.report("a", Status::STALE, "old");
  ASSERT_NE(diagnostics.find("a"), nullptr);
  EXPECT_EQ(diagnostics.find("a")->level, Status::STALE);
  EXPECT_EQ(diagnostics.find("a")->message, "old");
}

TEST_F(DiagnosticsTest, TwoWritersOfAComponentEachSayTheirOwn)
{
  // A node and its plugin: one topic, two writers, each with everything it knows.
  Diagnostics node(node_);
  Diagnostics plugin(node_);
  node.report("sensors", Status::OK, "fresh");
  plugin.report("localizer", Status::WARN, "spread");
  ASSERT_TRUE(node.publish(at(1.0)));
  ASSERT_TRUE(plugin.publish(at(1.0)));
  std::map<std::string, std::uint8_t> seen;
  in_.drain(
    [&](const Array & array, const crom::SampleInfo &) {
      for (const auto & status : array.status) {
        seen[status.name] = status.level;
      }
    });
  ASSERT_EQ(seen.size(), 2u);
  EXPECT_EQ(seen["sensors"], Status::OK);
  EXPECT_EQ(seen["localizer"], Status::WARN);
}
