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
/// \brief Whether a plugin keeps the rate it is configured with, as it tells it in the
/// diagnostics. When it runs is the schedule of CROM; here the test says it.

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"

#include "easynav_common/testing/Allocations.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

using crom::diagnostic_msgs::msg::DiagnosticStatus;
using easynav::RateMonitor;
using easynav::testing::Parameters;

namespace
{

const char kRtRate[] = "diagnostics.plugin.rt_rate";
const char kRate[] = "diagnostics.plugin.rate";

class Plugin : public easynav::MethodBase
{
public:
  using MethodBase::count_rt_run;
  using MethodBase::count_run;

protected:
  CountedRates counted_rates() const override {return {true, true};}
};

}  // namespace

class MethodBaseRateTest : public ::testing::Test
{
protected:
  void start(double rt_freq, double freq = 10.0)
  {
    method_.reset();
    node_ = std::make_unique<crom::Component>(
      "rate_test_node", "/",
      Parameters().set("plugin.rt_freq", rt_freq).set("plugin.freq", freq).arguments());
    make_plugin();
  }

  void make_plugin()
  {
    method_ = std::make_unique<Plugin>();
    method_->initialize(*node_, "plugin", nav_state_);
  }

  void rt_run() {method_->count_rt_run(time(), nav_state_);}
  void run() {method_->count_run(time(), nav_state_);}

  crom::Time time() const {return crom::Time::from_nanoseconds(std::llround(now_ * 1e9));}

  // Real-time runs every `period` (s) for `duration`.
  void rt_runs(double period, double duration)
  {
    for (const double end = now_ + duration; now_ + period <= end + 1e-9; ) {
      now_ += period;
      rt_run();
    }
  }

  std::optional<DiagnosticStatus> diagnostic(const std::string & key)
  {
    reader_.begin_cycle();
    if (!reader_.has(key)) {return std::nullopt;}
    return reader_.get<DiagnosticStatus>(key);
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> node_;
  std::unique_ptr<Plugin> method_;
  easynav::NavState state_;
  easynav::NavState nav_state_ {state_.view("rate_test_node")};
  easynav::NavState reader_ {state_.view("reader")};
  double now_ {100.0};
};

TEST_F(MethodBaseRateTest, OnRateReportsOkOnceAndNothingElse)
{
  start(30.0);
  rt_runs(1.0 / 30.0, 0.1);
  const auto status = diagnostic(kRtRate);
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->name, "plugin.rt_rate");
  EXPECT_EQ(status->hardware_id, "rate_test_node");
  EXPECT_NE(status->message.find("30.0 Hz"), std::string::npos) << status->message;
  const auto keys = reader_.get_group_keys("diagnostics");
  EXPECT_EQ(std::count(keys.begin(), keys.end(), kRtRate), 1);

  rt_runs(1.0 / 30.0, 10.0);
  EXPECT_EQ(diagnostic(kRtRate)->message, status->message) << "unchanged";
  EXPECT_EQ(reader_.changes(kRtRate), 1u) << "and not written again";
  EXPECT_EQ(method_->get_rt_rate_monitor().status(), RateMonitor::Status::OK);
  EXPECT_NEAR(method_->get_rt_rate_monitor().rate(), 30.0, 1.0);
  EXPECT_FALSE(diagnostic(kRate)) << "the other update never ran";
}

TEST_F(MethodBaseRateTest, ASlowCycleIsAWarningThatSaysForHowLongAndOkAgain)
{
  start(50.0);
  easynav::testing::LogCapture log;
  rt_runs(0.02, 2.0);
  ASSERT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::OK);

  // The real-time loop only manages 25 Hz: the plugin, configured at 50 Hz, cannot keep it.
  rt_runs(0.04, 1.1);
  auto status = *diagnostic(kRtRate);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_NE(status.message.find("rt_freq 50.0 Hz not kept"), std::string::npos) << status.message;
  EXPECT_NEAR(method_->get_rt_rate_monitor().rate(), 25.0, 1.5);

  rt_runs(0.04, 2.2);
  status = *diagnostic(kRtRate);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN) << "only reported, never an ERROR";
  EXPECT_EQ(method_->get_rt_rate_monitor().status(), RateMonitor::Status::ERROR);
  EXPECT_NE(status.message.find("not kept for"), std::string::npos) << status.message;
  EXPECT_EQ(log.count({"[plugin] rt_freq 50.0 Hz not kept"}, "WARN"), 2u) << "each change, once";

  rt_runs(0.02, 2.0);
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic(kRtRate)->message, "rt_freq 50.0 Hz kept");
  EXPECT_EQ(reader_.changes(kRtRate), 4u);
}

TEST_F(MethodBaseRateTest, ACycleSlowerThanTwoPeriodsButAMultipleIsNotReported)
{
  // 10 Hz in a loop of 30 ms: each run a little late, but still 10 per second.
  start(10.0);
  for (int run = 0, tick = 1; tick * 0.03 < 10.0; ++tick) {
    if (tick * 0.03 + 1e-9 >= run * 0.1) {
      now_ = 100.0 + tick * 0.03;
      rt_run();
      ++run;
    }
  }
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::OK);
  EXPECT_EQ(reader_.changes(kRtRate), 1u) << "never a warning";
}

TEST_F(MethodBaseRateTest, FasterThanConfiguredIsNotReported)
{
  // New data of a sensor makes a plugin run more often than its rate.
  start(10.0);
  rt_runs(0.03, 10.0);
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::OK);
  EXPECT_EQ(reader_.changes(kRtRate), 1u);
}

TEST_F(MethodBaseRateTest, NonRtRateIsItsOwnDiagnostic)
{
  start(10.0, 5.0);
  for (int i = 0; i < 200; ++i, now_ += 0.2) {
    run();
  }
  ASSERT_TRUE(diagnostic(kRate));
  EXPECT_EQ(diagnostic(kRate)->level, DiagnosticStatus::OK);
  EXPECT_NE(diagnostic(kRate)->message.find("freq 5.0 Hz"), std::string::npos);

  for (int i = 0; i < 50; ++i, now_ += 0.5) {  // 2 Hz instead of 5
    run();
  }
  EXPECT_EQ(diagnostic(kRate)->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic(kRate)->message.find("not kept for"), std::string::npos);
  EXPECT_EQ(method_->get_rate_monitor().status(), RateMonitor::Status::ERROR);
  EXPECT_FALSE(diagnostic(kRtRate));
}

TEST_F(MethodBaseRateTest, BlockingLongerThanAWindowIsReported)
{
  // Each update blocks the loop 1.5 s: no runs in between.
  start(10.0);
  rt_runs(0.1, 2.0);
  rt_runs(1.5, 6.0);
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic(kRtRate)->message.find("not kept for"), std::string::npos);
}

TEST_F(MethodBaseRateTest, ResetOnActivationForgetsTheTimeInactive)
{
  start(20.0);
  rt_runs(0.05, 2.0);
  now_ += 10.0;  // No cycles: EasyNav inactive
  method_->reset_rate_monitors();  // What the nodes do when activated
  rt_runs(0.05, 3.0);
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::OK);
  EXPECT_EQ(method_->get_rt_rate_monitor().slow_windows(), 0);
  EXPECT_EQ(reader_.changes(kRtRate), 1u) << "never a warning";
}

TEST_F(MethodBaseRateTest, ResetClearsAReportedSlowness)
{
  start(50.0);
  rt_runs(0.1, 4.0);
  ASSERT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::WARN);
  ASSERT_NE(diagnostic(kRtRate)->message.find("not kept for"), std::string::npos);
  method_->reset_rate_monitors();
  rt_run();
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic(kRtRate)->message, "rt_freq 50.0 Hz: measuring");
}

TEST_F(MethodBaseRateTest, WithoutResetTheTimeInactiveIsSlow)
{
  start(20.0);
  rt_runs(0.05, 2.0);
  now_ += 10.0;
  rt_run();
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic(kRtRate)->message.find("not kept for"), std::string::npos);
}

TEST_F(MethodBaseRateTest, AJumpBackInTimeIsNotSlowness)
{
  start(20.0);
  rt_runs(0.05, 2.0);
  now_ = 3.0;  // A simulation reset
  rt_runs(0.05, 3.0);
  EXPECT_EQ(reader_.changes(kRtRate), 1u) << "never a warning";
}

TEST_F(MethodBaseRateTest, ANewInstanceReplacesAStaleWarning)
{
  start(50.0);
  rt_runs(0.1, 4.0);
  ASSERT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::WARN);

  make_plugin();  // Reconfigured
  rt_run();
  EXPECT_EQ(diagnostic(kRtRate)->level, DiagnosticStatus::OK);
}

TEST_F(MethodBaseRateTest, PluginsOfTheSameNameInTwoNodesHaveADiagnosticEach)
{
  // As a localizer and a maps manager both named "costmap": a key has one writer.
  start(10.0);
  crom::Component other_node("other_node", "/", Parameters().arguments());
  auto other_nav_state = state_.view("other_node");
  Plugin other;
  other.initialize(other_node, "plugin", other_nav_state);
  for (int i = 0; i < 40; ++i, now_ += 0.1) {
    run();
    if (i % 4 == 0) {
      ASSERT_NO_THROW(other.count_run(time(), other_nav_state));
    }
  }
  EXPECT_EQ(diagnostic(kRate)->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic(kRate)->hardware_id, "rate_test_node");
  const auto status = diagnostic("diagnostics.other_node.plugin.rate");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::WARN);
  EXPECT_EQ(status->name, "other_node.plugin.rate");
  EXPECT_EQ(status->hardware_id, "other_node");
  // Both updates of both, declared when they initialized.
  EXPECT_EQ(
    reader_.get_group_keys("diagnostics"),
    (std::vector<std::string>{"diagnostics.plugin.rt_rate", "diagnostics.plugin.rate",
      "diagnostics.other_node.plugin.rt_rate", "diagnostics.other_node.plugin.rate"}));
}

TEST_F(MethodBaseRateTest, ItsDiagnosticsAreDeclaredWhenItInitializesNotWhenFirstSaid)
{
  start(30.0);
  // In the group, with no value yet: saying the first one makes no key.
  EXPECT_EQ(
    reader_.get_group_keys("diagnostics"),
    (std::vector<std::string>{kRtRate, kRate}));
  EXPECT_FALSE(diagnostic(kRtRate));
  const std::uint64_t version = reader_.keys_version();
  rt_runs(1.0 / 30.0, 0.1);
  EXPECT_TRUE(diagnostic(kRtRate));
  EXPECT_EQ(reader_.keys_version(), version);
  // Initialized again (configured again): the same keys, nothing new.
  make_plugin();
  EXPECT_EQ(reader_.keys_version(), version);
}

TEST_F(MethodBaseRateTest, OnlyTheRatesItsBaseCountsAreDeclared)
{
  // As a planner: only the update that is not real-time is counted.
  struct NotRealTime : easynav::MethodBase
  {
    using MethodBase::count_rt_run;
    using MethodBase::count_run;
    CountedRates counted_rates() const override {return {false, true};}
  };
  start(30.0);
  NotRealTime plugin;
  plugin.initialize(*node_, "planner", nav_state_);
  const auto keys = reader_.get_group_keys("diagnostics");
  EXPECT_EQ(std::count(keys.begin(), keys.end(), "diagnostics.planner.rate"), 1);
  EXPECT_EQ(std::count(keys.begin(), keys.end(), "diagnostics.planner.rt_rate"), 0)
    << "a key of an update it has not would take the name of another plugin's";
  EXPECT_NO_THROW(plugin.count_run(time(), nav_state_));
  EXPECT_THROW(plugin.count_rt_run(time(), nav_state_), std::logic_error)
    << "a rate counted that its base does not declare is a mistake of the base";
  // And none at all by default.
  struct Neither : easynav::MethodBase {};
  Neither none;
  none.initialize(*node_, "none", nav_state_);
  const auto after = reader_.get_group_keys("diagnostics");
  EXPECT_EQ(after.size(), keys.size());
}

TEST_F(MethodBaseRateTest, ItsNavigationStateIsGivenOnlyWhileItInitializes)
{
  struct Declaring : Plugin
  {
    void on_initialize() override
    {
      declare<int>("plugin.count");
      declare_diagnostic("diagnostics.plugin.own");
    }
    void declare_later() {declare<int>("plugin.later");}
  };
  start(30.0);
  Declaring plugin;
  plugin.initialize(*node_, "plugin_b", nav_state_);
  EXPECT_TRUE(reader_.can_set("plugin.later"));
  EXPECT_FALSE(reader_.can_set("plugin.count")) << "declared, written by its node";
  const auto keys = reader_.get_group_keys("diagnostics");
  EXPECT_EQ(std::count(keys.begin(), keys.end(), "diagnostics.plugin.own"), 1);
  EXPECT_THROW(plugin.declare_later(), std::runtime_error);
  // Neither after an initialization that failed.
  struct Failing : Declaring
  {
    void on_initialize() override {throw std::runtime_error("no");}
  };
  Failing failing;
  EXPECT_THROW(failing.initialize(*node_, "plugin_c", nav_state_), std::runtime_error);
  EXPECT_THROW(failing.declare_later(), std::runtime_error);
}

TEST_F(MethodBaseRateTest, WhileNothingChangesItAllocatesNothing)
{
  start(100.0);
  rt_run();
  EXPECT_EQ(easynav::testing::allocations_of([&] {rt_runs(0.01, 5.0);}), 0u);
  EXPECT_GT(method_->get_rt_rate_monitor().rate(), 90.0) << "windows closed meanwhile";
}
