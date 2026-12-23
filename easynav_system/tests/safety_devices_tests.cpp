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
/// \brief Several devices on the safety channel: the most restrictive wins.

#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_system/safety/SafetyDevices.hpp"

using easynav::safety::SafetyDevices;
using Condition = SafetyDevices::Condition;

namespace
{

constexpr double kInf = std::numeric_limits<double>::infinity();
const crom::Time t0 = crom::Time::from_nanoseconds(1'000'000'000'000);

crom::Time at(double seconds) {return t0 + crom::Duration::from_seconds(seconds);}

SafetyDevices::Status says(
  const std::string & name, bool stop, double linear = kInf, double angular = 1.0)
{
  SafetyDevices::Status msg;
  msg.header.frame_id = name;
  msg.protective_stop = stop;
  msg.speed_limited = linear != kInf;
  msg.max_linear_vel = msg.speed_limited ? linear : 0.0;
  msg.max_angular_vel = msg.speed_limited ? angular : 0.0;
  return msg;
}

class SafetyDevicesTest : public ::testing::Test
{
protected:
  SafetyDevicesTest() {devices_.configure(0.5);}

  void hear(const SafetyDevices::Status & msg, double when, std::uint64_t writer = 1)
  {
    devices_.received(msg, writer, at(when), at(when));
  }

  std::string who(double when) {return devices_.name(devices_.evaluate(at(when)).device);}

  SafetyDevices devices_;
};

}  // namespace

TEST_F(SafetyDevicesTest, WithNobodyItIsAProtectiveStop)
{
  const auto all = devices_.evaluate(t0);
  EXPECT_TRUE(all.state.protective_stop);
  EXPECT_TRUE(all.state.status_lost);
  EXPECT_EQ(all.condition, Condition::NO_STATUS);
  EXPECT_EQ(all.device, -1);
  EXPECT_STREQ(devices_.name(-1), "");
  EXPECT_EQ(devices_.last_status(-1), nullptr);
  EXPECT_STREQ(devices_.invalid_reason(-1), "");
  EXPECT_STREQ(devices_.name(7), "");
  devices_.expired();  // Of nobody: nothing.
}

TEST_F(SafetyDevicesTest, NobodyLiftsTheStopOfAnother)
{
  hear(says("plc", false), 0.0);
  hear(says("scanner", true), 0.1);
  hear(says("plc", false), 0.2);  // The last to speak: it does not count more.
  auto all = devices_.evaluate(at(0.2));
  EXPECT_TRUE(all.state.protective_stop);
  EXPECT_FALSE(all.state.status_lost);
  EXPECT_EQ(all.condition, Condition::VALID);
  EXPECT_STREQ(devices_.name(all.device), "scanner");
  ASSERT_NE(devices_.last_status(all.device), nullptr);
  EXPECT_TRUE(devices_.last_status(all.device)->protective_stop);

  // Only who asked for it.
  hear(says("scanner", false), 0.3);
  all = devices_.evaluate(at(0.3));
  EXPECT_FALSE(all.state.protective_stop);
  EXPECT_EQ(all.device, 0) << "nobody restricts: who spoke last is no news";
}

TEST_F(SafetyDevicesTest, TheLowestOfEachLimitApplies)
{
  hear(says("a", false, 0.5, 0.2), 0.0);
  hear(says("b", false, 0.3, 0.9), 0.0);
  hear(says("c", false), 0.0);
  const auto all = devices_.evaluate(at(0.0));
  EXPECT_FALSE(all.state.protective_stop);
  EXPECT_DOUBLE_EQ(all.state.max_linear_vel, 0.3);
  EXPECT_DOUBLE_EQ(all.state.max_angular_vel, 0.2);
  // A stop and a limit: both.
  hear(says("c", true), 0.1);
  const auto stopped = devices_.evaluate(at(0.1));
  EXPECT_TRUE(stopped.state.protective_stop);
  EXPECT_DOUBLE_EQ(stopped.state.max_linear_vel, 0.3);
  EXPECT_EQ(who(0.1), "c");
}

TEST_F(SafetyDevicesTest, OneThatGoesSilentStopsTheRobotAlthoughTheOthersSpeak)
{
  hear(says("plc", false), 0.0);
  hear(says("scanner", false), 0.0);
  hear(says("plc", false), 0.4);
  EXPECT_FALSE(devices_.evaluate(at(0.5)).state.protective_stop) << "exactly the timeout";
  hear(says("plc", false), 0.6);
  auto all = devices_.evaluate(at(0.6));
  EXPECT_TRUE(all.state.protective_stop);
  EXPECT_TRUE(all.state.status_lost);
  EXPECT_EQ(all.condition, Condition::STALE);
  EXPECT_STREQ(devices_.name(all.device), "scanner");
  // It speaks again, also from another publisher (started again): the same device.
  hear(says("scanner", false), 0.7, 99);
  all = devices_.evaluate(at(0.7));
  EXPECT_FALSE(all.state.protective_stop);
  EXPECT_FALSE(all.state.status_lost);
}

TEST_F(SafetyDevicesTest, AnInvalidStatusOfOneIsNotCoveredByTheOthers)
{
  hear(says("plc", false), 0.0);
  hear(says("scanner", false, -1.0), 0.0);
  hear(says("plc", false), 0.1);
  auto all = devices_.evaluate(at(0.1));
  EXPECT_TRUE(all.state.protective_stop);
  EXPECT_EQ(all.condition, Condition::INVALID);
  EXPECT_STREQ(devices_.name(all.device), "scanner");
  EXPECT_NE(std::string(devices_.invalid_reason(all.device)).find("max_linear_vel = -1"),
    std::string::npos);
  hear(says("scanner", false, 0.4), 0.2);
  EXPECT_FALSE(devices_.evaluate(at(0.2)).state.protective_stop);
}

TEST_F(SafetyDevicesTest, WithoutNamesTheyAreToldByTheirPublisher)
{
  hear(says("", true), 0.0, 1);
  hear(says("", false), 0.1, 2);
  EXPECT_TRUE(devices_.evaluate(at(0.1)).state.protective_stop);
  hear(says("", false), 0.2, 1);
  EXPECT_FALSE(devices_.evaluate(at(0.2)).state.protective_stop);
}

TEST_F(SafetyDevicesTest, ANamelessOneThatStartsAgainTakesItsPlace)
{
  hear(says("", false), 0.0, 1);
  EXPECT_TRUE(devices_.evaluate(at(1.0)).state.status_lost);
  hear(says("", false), 1.1, 2);
  EXPECT_FALSE(devices_.evaluate(at(1.1)).state.status_lost) << "the same, started again";
  // But not that of one with a name, which is still missed.
  hear(says("scanner", false), 1.1, 3);
  hear(says("", false), 2.0, 2);
  hear(says("", false), 2.0, 4);
  EXPECT_TRUE(devices_.evaluate(at(2.0)).state.status_lost);
  EXPECT_EQ(who(2.0), "scanner");
}

TEST_F(SafetyDevicesTest, WhatCannotBeReadIsAStopUntilTheNextStatus)
{
  hear(says("plc", false), 0.0);
  devices_.unreadable("cut short");
  auto all = devices_.evaluate(at(0.0));
  EXPECT_TRUE(all.state.protective_stop);
  EXPECT_EQ(all.condition, Condition::INVALID);
  EXPECT_NE(std::string(devices_.invalid_reason(all.device)).find("cut short"), std::string::npos);
  hear(says("plc", false), 0.1);
  EXPECT_FALSE(devices_.evaluate(at(0.1)).state.protective_stop);
}

TEST_F(SafetyDevicesTest, OneThatSaysItIsNotGoodAnyMoreIsLost)
{
  hear(says("plc", false), 0.0);
  devices_.expired();
  EXPECT_EQ(devices_.evaluate(at(0.0)).condition, Condition::STALE);
}

TEST_F(SafetyDevicesTest, MoreThanItCanFollowIsAStopUntilConfiguredAgain)
{
  for (std::size_t i = 0; i < SafetyDevices::kMost; ++i) {
    hear(says("device" + std::to_string(i), false), 0.0);
  }
  EXPECT_FALSE(devices_.evaluate(at(0.0)).state.protective_stop);
  hear(says("one more", false), 0.0);
  const auto all = devices_.evaluate(at(0.0));
  EXPECT_TRUE(all.state.protective_stop);
  EXPECT_NE(
    std::string(devices_.invalid_reason(all.device)).find("more than 8"), std::string::npos);
  devices_.configure(0.5);
  EXPECT_EQ(devices_.evaluate(at(0.0)).condition, Condition::NO_STATUS) << "all forgotten";
}
