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
/// \brief What Diagnostics allocates in a real-time step once warm: nothing, while it repeats
/// what it said and while what it says changes among texts it already said.

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/testing/Allocations.hpp"
#include "easynav_common/testing/Domain.hpp"

using easynav::Diagnostics;
using easynav::testing::allocations_of;
using namespace std::chrono_literals;

namespace
{
const char kLong[] = "a message longer than what a string keeps inside itself";
}  // namespace

class DiagnosticsAllocationTest : public ::testing::Test
{
protected:
  static Diagnostics::Status status(const std::string & name, std::uint8_t level)
  {
    Diagnostics::Status status;
    status.name = name;
    status.level = level;
    status.message = kLong;
    status.hardware_id = kLong;
    status.values.resize(2);
    status.values[0].key = kLong;
    status.values[1].value = kLong;
    return status;
  }

  easynav::testing::Domain domain_;
  crom::Component node_ {"diagnosed", "/", easynav::testing::Parameters().arguments()};
  Diagnostics diagnostics_ {node_};
  crom::Time now_ {crom::Time() + 100s};
};

TEST_F(DiagnosticsAllocationTest, TheCounterSeesAllocations)
{
  EXPECT_GE(allocations_of([] {auto text = std::make_unique<std::string>(kLong);}), 2u);
  EXPECT_EQ(allocations_of([] {}), 0u);
}

TEST_F(DiagnosticsAllocationTest, RepeatingWhatItSaidAllocatesNothing)
{
  diagnostics_.report(status("sensors", 0));
  diagnostics_.report(status("a_name_longer_than_a_short_string", 1));
  ASSERT_TRUE(diagnostics_.publish(now_));
  ASSERT_TRUE(diagnostics_.publish(now_ += 1s));
  EXPECT_EQ(
    allocations_of(
      [&] {
        for (int i = 0; i < 200; ++i) {
          ASSERT_TRUE(diagnostics_.publish(now_ += 1s));
          ASSERT_FALSE(diagnostics_.publish(now_ += 1ms));
        }
      }), 0u);
}

TEST_F(DiagnosticsAllocationTest, ChangingAmongWhatItAlreadySaidAllocatesNothing)
{
  const auto good = status("sensors", 0);
  const auto bad = status("sensors", 2);
  for (int i = 0; i < 4; ++i) {
    diagnostics_.report(i % 2 == 0 ? good : bad);
    ASSERT_TRUE(diagnostics_.publish(now_));
  }
  EXPECT_EQ(
    allocations_of(
      [&] {
        for (int i = 0; i < 200; ++i) {
          ASSERT_TRUE(diagnostics_.report(i % 2 == 0 ? good : bad));
          ASSERT_TRUE(diagnostics_.publish(now_));
        }
      }), 0u);
}

TEST_F(DiagnosticsAllocationTest, OneTakenBackIsNotSentAgain)
{
  // What is sent is kept from one time to the next: no more statuses than there are now.
  auto in = node_.connect_in<crom::diagnostic_msgs::msg::DiagnosticArray>("diagnostics");
  diagnostics_.report(status("one", 0));
  diagnostics_.report(status("two", 1));
  ASSERT_TRUE(diagnostics_.publish(now_));
  ASSERT_NE(in.get(), nullptr);
  ASSERT_EQ(in.get()->status.size(), 2u);
  ASSERT_TRUE(diagnostics_.remove("one"));
  ASSERT_TRUE(diagnostics_.publish(now_));
  const auto * said = in.get();
  ASSERT_NE(said, nullptr);
  ASSERT_EQ(said->status.size(), 1u);
  EXPECT_EQ(said->status[0].name, "two");
  EXPECT_EQ(said->status[0].level, 1);
  EXPECT_EQ(said->status[0].values.size(), 2u);
}
