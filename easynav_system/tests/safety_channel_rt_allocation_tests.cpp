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
/// \brief What the supervisor does for the safety channel in every real-time cycle allocates
/// nothing once warm.

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <new>
#include <string>

#include "gtest/gtest.h"

#include "crom/crom.hpp"
#include "crom/easynav_interfaces/msg/safety_status.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_system/safety/SafetySupervisor.hpp"

using namespace std::chrono_literals;
using crom::easynav_interfaces::msg::SafetyStatus;
using easynav::NavState;
using easynav::testing::Parameters;

namespace
{
std::atomic<bool> counting {false};
std::atomic<size_t> allocations {0};
}  // namespace

// Counts every allocation made while counting is on (this test binary only).
void * operator new(std::size_t size)
{
  if (counting) {++allocations;}
  if (void * p = std::malloc(size ? size : 1)) {return p;}
  throw std::bad_alloc();
}
// GCC (-O2) doesn't see that the replaced operator new uses malloc
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}
#pragma GCC diagnostic pop

class SafetyChannelRtAllocationTest : public ::testing::Test
{
protected:
  SafetyChannelRtAllocationTest()
  {
    setenv("ROS_LOG_DIR", domain_.dir().c_str(), 1);
    EXPECT_TRUE(supervisor_.check_system(node_));
    supervisor_.on_configured({{"system_node", &node_}}, system_);
    supervisor_.on_activate();
  }

  // The safety stage at `now`, counted.
  void cycle(crom::Time now)
  {
    counting = true;
    system_.begin_cycle();
    (void)supervisor_.cycle_rt(system_, now);
    counting = false;
  }

  easynav::testing::Domain domain_;
  crom::Component node_ {"system_node", "/",
    Parameters().set("safety.status.timeout", 0.5).arguments()};
  easynav::safety::SafetySupervisor supervisor_;
  NavState state_;
  NavState system_ {state_.view("system_node")};
  NavState reader_ {state_.view("test")};
  crom::Component plc_ {"plc", "/", Parameters().arguments()};
  crom::Out<SafetyStatus> out_ {plc_.connect_out<SafetyStatus>("/easynav_safety_status")};
};

TEST_F(SafetyChannelRtAllocationTest, ANewStatusInEveryCycleAllocatesNothing)
{
  SafetyStatus status;
  status.active_field = "a field with a name longer than a small string";
  for (int i = 0; i < 20; ++i) {
    out_.set(status);
    cycle(crom::now());
  }
  allocations = 0;
  for (int i = 0; i < 1000; ++i) {
    status.header.stamp.sec = i;
    out_.set(status);
    cycle(crom::now());
  }
  EXPECT_EQ(allocations.load(), 0u);
  reader_.begin_cycle();
  EXPECT_FALSE(
    reader_.get<easynav::SafetyChannelState>(easynav::kSafetyStatusKey).protective_stop);
}

TEST_F(SafetyChannelRtAllocationTest, NorDoItsChangesOnceEachWasSeen)
{
  // Free, limited, stopped, invalid and lost, one after another: each reported.
  SafetyStatus status;
  status.active_field = "a field with a name longer than a small string";
  const auto turn = [&](int i) {
      status.protective_stop = i % 5 == 1;
      status.speed_limited = i % 5 == 2 || i % 5 == 3;
      status.max_linear_vel = i % 5 == 3 ? std::numeric_limits<double>::quiet_NaN() : 0.3;
      status.max_angular_vel = 0.123456789;
      out_.set(status);
      cycle(i % 5 == 4 ? crom::now() + 1s : crom::now());
    };
  for (int i = 0; i < 50; ++i) {
    turn(i);
  }
  reader_.begin_cycle();
  const auto reported = reader_.changes("diagnostics.safety_status");
  allocations = 0;
  for (int i = 0; i < 500; ++i) {
    turn(i);
  }
  EXPECT_EQ(allocations.load(), 0u);
  reader_.begin_cycle();
  EXPECT_EQ(reader_.changes("diagnostics.safety_status"), reported + 500);
}

TEST_F(SafetyChannelRtAllocationTest, TheCounterSeesAllocations)
{
  // Negative control: the first time, each key is made.
  allocations = 0;
  cycle(crom::now());
  EXPECT_GT(allocations.load(), 0u);
}
