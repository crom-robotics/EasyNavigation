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
/// \brief What the controller asks for reaches the robot within its acceleration limits.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/Time.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;

namespace
{
constexpr double kLinearAcc = 0.2;     // m/s^2
constexpr double kLinearDecel = 0.3;   // m/s^2
constexpr double kAngularAcc = 0.4;    // rad/s^2
constexpr double kAngularDecel = 0.6;  // rad/s^2
constexpr double kTolerance = 1e-6;
}  // namespace

// EasyNav running with the controller of the tests, which asks for what the test says in
// every real-time cycle (100 Hz), and a robot that keeps every command it is sent.
class SystemVelocitySmoothingTest : public SystemTest
{
protected:
  SystemVelocitySmoothingTest()
  : system_(arguments(
        {"controller_node:robot_limits.max_linear_vel:=1.0",
          "controller_node:robot_limits.min_linear_vel:=-1.0",
          "controller_node:robot_limits.max_angular_vel:=2.0",
          "controller_node:robot_limits.max_linear_acc:=0.2",
          "controller_node:robot_limits.max_linear_decel:=0.3",
          "controller_node:robot_limits.max_angular_acc:=0.4",
          "controller_node:robot_limits.max_angular_decel:=0.6",
          // Stamped, so each command carries the time it was computed at.
          "controller_node:use_cmd_vel_stamped:=true",
          "controller_node:dummy.rt_freq:=100.0"}, Plugins::TEST)),
    mine_(system_.nav_state().view("test")),
    robot_("robot", "/", Parameters().arguments()),
    cmd_vel_(robot_.connect_in<TwistStamped>("/cmd_vel_stamped", events(4000))),
    run_(system_)
  {
  }

  void SetUp() override
  {
    ASSERT_TRUE(run_.wait_for(State::Active));
  }

  // The controller asks for (vx, wz) for `duration`.
  void ask(double vx, double wz, std::chrono::milliseconds duration)
  {
    mine_.set("test.command", command(vx, wz));
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      listen();
      std::this_thread::sleep_for(5ms);
    }
    listen();
  }

  void listen()
  {
    cmd_vel_.drain(
      [this](const TwistStamped & cmd, const crom::SampleInfo &) {received_.push_back(cmd);});
  }

  // Every change between consecutive commands, on both axes, is within the acceleration
  // (speeding up) or deceleration (slowing down) limit over the time between them.
  void expect_smoothed(std::size_t from = 0) const
  {
    ASSERT_GT(received_.size(), from + 2);
    for (std::size_t i = from + 1; i < received_.size(); ++i) {
      const auto & prev = received_[i - 1];
      const auto & curr = received_[i];
      const double dt = (easynav::to_time(curr.header.stamp) -
        easynav::to_time(prev.header.stamp)).seconds();
      auto check = [&](double a, double b, double acc, double decel, const char * axis) {
          const double limit = (std::abs(b) < std::abs(a) ? decel : acc) * dt;
          EXPECT_LE(std::abs(b - a), limit + kTolerance) <<
            axis << " step " << i << ": " << a << " -> " << b << " in " << dt << " s";
        };
      check(prev.twist.linear.x, curr.twist.linear.x, kLinearAcc, kLinearDecel, "linear");
      check(prev.twist.angular.z, curr.twist.angular.z, kAngularAcc, kAngularDecel, "angular");
    }
  }

  SystemNode system_;
  NavState mine_;
  crom::Component robot_;
  crom::In<TwistStamped> cmd_vel_;
  std::vector<TwistStamped> received_;
  Running run_;
};

TEST_F(SystemVelocitySmoothingTest, SpeedingUpIsSmoothed)
{
  // Full speed asked from standstill: after 1 s, at most acc * 1 s, far from the target.
  ask(1.0, 2.0, 1000ms);

  ASSERT_GT(received_.size(), 50u);
  expect_smoothed();
  const auto & last = received_.back().twist;
  EXPECT_LE(last.linear.x, kLinearAcc * 1.2);
  EXPECT_GT(last.linear.x, kLinearAcc * 0.7) << "it must actually be moving towards the target";
  EXPECT_LE(last.angular.z, kAngularAcc * 1.2);
  EXPECT_GT(last.angular.z, kAngularAcc * 0.7);
  for (std::size_t i = 1; i < received_.size(); ++i) {
    EXPECT_GE(received_[i].twist.linear.x, received_[i - 1].twist.linear.x) << "monotonic";
  }
}

TEST_F(SystemVelocitySmoothingTest, StoppingIsSmoothed)
{
  ask(1.0, 2.0, 1000ms);
  const double reached = received_.back().twist.linear.x;
  ASSERT_GT(reached, 0.1);

  // The controller asks to stop dead: it brakes within the deceleration limit.
  const auto from = received_.size() - 1;
  ask(0.0, 0.0, 1500ms);
  expect_smoothed(from);
  ASSERT_GT(received_.size(), from + 3);
  // (One more command towards the target may have been on its way when it was asked.)
  EXPECT_GT(received_[from + 2].twist.linear.x, 0.0) << "not a dead stop in one step";
  EXPECT_DOUBLE_EQ(received_.back().twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(received_.back().twist.angular.z, 0.0);
}

TEST_F(SystemVelocitySmoothingTest, ChangeOfDirectionGoesThroughZero)
{
  ask(1.0, 2.0, 1000ms);
  const auto from = received_.size() - 1;

  // Straight to reversing: decelerate to zero, then accelerate backwards, never jumping sign.
  ask(-1.0, -2.0, 2500ms);
  expect_smoothed(from);
  bool passed_through_zero = false;
  for (std::size_t i = from + 1; i < received_.size(); ++i) {
    const double a = received_[i - 1].twist.linear.x;
    const double b = received_[i].twist.linear.x;
    EXPECT_FALSE(a > 0.0 && b < 0.0) << "sign jump at step " << i << ": " << a << " -> " << b;
    passed_through_zero |= (b == 0.0);
  }
  EXPECT_TRUE(passed_through_zero);
  EXPECT_LT(received_.back().twist.linear.x, 0.0) << "it ends up reversing";
}

TEST_F(SystemVelocitySmoothingTest, TheStopOfADeactivationIsSmoothedToo)
{
  ask(1.0, 2.0, 1000ms);
  const auto from = received_.size() - 1;
  ASSERT_GT(received_.back().twist.linear.x, 0.1);

  // Braking in a ramp while the transition is made: the last command is an exact stop.
  // (Listening meanwhile: the robot keeps the last command only.)
  std::atomic<bool> asked {false};
  bool deactivated = false;
  std::thread asking([&] {
      deactivated = run_.ask(crom::Transition::Deactivate);
      asked = true;
    });
  while (!asked) {
    listen();
    std::this_thread::sleep_for(2ms);
  }
  asking.join();
  listen();
  ASSERT_TRUE(deactivated) << run_.why();
  // (Commands towards the target were still on their way when it was asked.)
  std::size_t peak = from;
  for (std::size_t i = from + 1; i < received_.size(); ++i) {
    if (received_[i].twist.linear.x >= received_[peak].twist.linear.x) {peak = i;}
  }
  ASSERT_GT(received_.size(), peak + 5) << "a ramp, not one stop";
  for (std::size_t i = peak + 1; i < received_.size(); ++i) {
    EXPECT_LE(
      received_[i - 1].twist.linear.x - received_[i].twist.linear.x,
      kLinearDecel * 0.02 + kTolerance) << "step " << i;
  }
  EXPECT_EQ(received_.back().twist, Twist());
}
