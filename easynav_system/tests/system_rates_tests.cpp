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
/// \brief The whole of EasyNav, running, says of each plugin whether it keeps its frequency:
/// a warning in the diagnostics, never more (official SystemSafetyModeTest).

#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;

// EasyNav (not in safety mode) with the controller "ctrl", which blocks each of its updates.
class SystemRatesTest : public SystemTest
{
protected:
  void start(double frequency, double hang_time)
  {
    // (The controller computes once a localizer says where the robot is.)
    system_ = std::make_unique<SystemNode>(
      arguments(
    {
      "controller_node:controller_types:=['ctrl']",
      "controller_node:ctrl.plugin:=easynav_controller/FaultyController",
      "controller_node:ctrl.fault:=" + std::string(hang_time > 0.0 ? "hang" : "none"),
      "controller_node:ctrl.fault_after:=0",
      "controller_node:ctrl.hang_time:=" + std::to_string(hang_time),
      "controller_node:ctrl.rt_freq:=" + std::to_string(frequency),
      "localizer_node:dummy.plugin:=easynav_localizer/FaultyLocalizer",
      "localizer_node:dummy.rt_freq:=50.0",
      // A rate kept is a promise of real time only (CROM 16.18): asked where permitted.
      "system_node:use_real_time:=true"}));
    seen_.emplace(*system_, "reader");
    run_ = std::make_unique<Running>(*system_);
    ASSERT_TRUE(run_->wait_for(State::Active));
  }

  std::optional<DiagnosticStatus> rate(const std::string & of = "ctrl.rt_rate")
  {
    return diagnostic(*seen_, "diagnostics." + of);
  }

  // Waits until the controller is reported as slow for several windows.
  bool is_reported_slow()
  {
    return until(
      [&] {
        const auto told = rate();
        return told && told->message.find("not kept for") != std::string::npos;
      }, 20s);
  }

  void expect_only_reported()
  {
    EXPECT_EQ(system_->state(), State::Active);
    EXPECT_FALSE(system_->is_shutdown_requested()) << system_->get_shutdown_reason();
  }

  std::unique_ptr<SystemNode> system_;
  std::optional<TestView> seen_;
  std::unique_ptr<Running> run_;
};

TEST_F(SystemRatesTest, AComponentKeepingItsFrequencyIsReportedOk)
{
  // 30 Hz in the 100 Hz real-time loop.
  start(30.0, 0.0);
  EXPECT_TRUE(
    until(
      [&] {
        const auto told = rate();
        return told && told->message == "rt_freq 30.0 Hz: measuring";
      }));
  std::this_thread::sleep_for(2500ms);
  ASSERT_TRUE(rate());
  EXPECT_EQ(rate()->name, "ctrl.rt_rate");
  if (real_time()) {
    EXPECT_EQ(rate()->level, DiagnosticStatus::OK) << rate()->message;
    // Nothing changed: it was written once.
    EXPECT_EQ(look(*seen_).changes("diagnostics.ctrl.rt_rate"), 1u) << rate()->message;
  }
}

TEST_F(SystemRatesTest, AComponentThatCannotKeepItsFrequencyIsOnlyAWarning)
{
  // 100 Hz, but each update blocks 15 ms.
  start(100.0, 0.015);
  ASSERT_TRUE(is_reported_slow());
  const auto status = rate();
  EXPECT_EQ(status->level, DiagnosticStatus::WARN) << status->message;
  EXPECT_NE(status->message.find("rt_freq 100.0 Hz not kept for"), std::string::npos) <<
    status->message;
  EXPECT_EQ(status->hardware_id, "controller_node");
  const auto keys = look(*seen_).get_group_keys("diagnostics");
  EXPECT_NE(std::find(keys.begin(), keys.end(), "diagnostics.ctrl.rt_rate"), keys.end());
  expect_only_reported();
}

TEST_F(SystemRatesTest, AComponentBlockingLongerThanAWindowIsReported)
{
  // 10 Hz, but each update blocks 1.2 s: longer than the window of 1 s.
  start(10.0, 1.2);
  ASSERT_TRUE(is_reported_slow());
  EXPECT_EQ(rate()->level, DiagnosticStatus::WARN) << rate()->message;
  expect_only_reported();
}

TEST_F(SystemRatesTest, TheTimeInactiveIsNotSlowness)
{
  start(30.0, 0.0);
  std::this_thread::sleep_for(1500ms);
  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  std::this_thread::sleep_for(3s);
  ASSERT_TRUE(run_->ask(crom::Transition::Activate)) << run_->why();
  std::this_thread::sleep_for(2500ms);
  // Of no plugin: each one is told once, and it was fine. That a rate is kept is a promise of
  // the real-time loop with real time only; the slow loop never has it (CROM 16.18).
  for (const std::string of : {"ctrl.rt_rate", "dummy.rt_rate"}) {
    const auto told = rate(of);
    ASSERT_TRUE(told) << of;
    if (real_time()) {
      EXPECT_EQ(told->level, DiagnosticStatus::OK) << told->message;
      EXPECT_EQ(look(*seen_).changes("diagnostics." + of), 1u) << of;
    }
  }
  // The localizer, the planner and the maps manager are all "dummy": a key for each.
  std::size_t others = 0;
  for (const auto & key : look(*seen_).get_group_keys("diagnostics")) {
    if (key.find("dummy.rate") != std::string::npos) {
      ++others;
      EXPECT_TRUE(diagnostic(*seen_, key)) << key << ": told";
    }
  }
  EXPECT_EQ(others, 3u);
}
