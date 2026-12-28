// Copyright 2026 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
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
/// \brief EasyNav checked against the system of its robot: in safety mode nothing moves unless
/// it fits.

#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_system/SystemCheck.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using easynav::SystemCheckPrograms;
using easynav::SystemCheckResult;
using easynav::check_this_process;
using State = crom::State;
using Strings = std::vector<std::string>;

namespace
{

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

std::string contents(const std::filesystem::path & path)
{
  std::ifstream in(path);
  return {std::istreambuf_iterator<char>(in), {}};
}

}  // namespace

class SystemCheckTest : public SystemTest
{
protected:
  SystemCheckTest()
  {
    std::filesystem::create_directories(dir_);
    write("robot.system.yaml", system_file("[]", "[]"));
  }
  ~SystemCheckTest() override {std::filesystem::remove_all(dir_);}

  std::string write(const std::string & name, const std::string & text) const
  {
    std::ofstream(dir_ / name) << text;
    return (dir_ / name).string();
  }

  std::string script(const std::string & name, const std::string & body) const
  {
    const auto path = write(name, "#!/bin/sh\n" + body + "\n");
    chmod(path.c_str(), 0755);
    return path;
  }

  // What safety mode needs proven of the real-time chain: its processor and its costs.
  static constexpr char kBudgets[] =
    "budgets:\n  /system_node:safety: 300us\n  /system_node:heartbeat: 100us\n"
    "  /sensors_node:rt: 300us\n  /localizer_node:rt: 300us\n  /controller_node:rt: 300us\n"
    "  /recovery_node:rt: 300us\n  /controller_node:cmd_vel: 100us\n";

  static std::string system_file(const std::string & external, const std::string & multi)
  {
    return "system: robot\nmachines:\n  robot:\n    ssh: localhost\n    processes:\n"
           "      easynav:\n        run: not_run_by_the_check\n        cpus: [0]\nexternal: " +
           external + "\nmulti: " + multi + "\n" + kBudgets;
  }

  // A check whose two programs are scripts.
  SystemCheckResult check(
    const std::string & itself, const std::string & crom,
    std::chrono::milliseconds timeout = 10000ms) const
  {
    SystemCheckPrograms programs;
    programs.itself = {script("itself", itself), "--of", "its own"};
    programs.crom = script("crom", crom);
    programs.timeout = timeout;
    return check_this_process(file_, "easynav", programs);
  }

  // The command line of EasyNav in safety mode, with this system file.
  Strings safe_command(const std::string & file) const
  {
    auto command = arguments(safe({"system_node:safety.system_file:=" + file}));
    command.insert(command.begin(), SYSTEM_MAIN);
    return command;
  }

  const std::filesystem::path dir_ {std::filesystem::temp_directory_path() /
    ("easynav_system_check_tests_" + std::to_string(getpid()))};
  const std::string file_ {(dir_ / "robot.system.yaml").string()};
};

// ---- The two programs of a check

TEST_F(SystemCheckTest, ItDescribesItselfAndCromChecksItInItsPlaceOfTheSystem)
{
  const auto result = check(
    "echo \"$1 $2 $ROS_AUTOMATIC_DISCOVERY_RANGE\" > \"$CROM_DESCRIBE\"",
    "echo \"args: $1 $2 $3 ${4%%=*}\"; echo \"said: $(cat \"${4#*=}\")\"; "
    "echo \"describe: ${CROM_DESCRIBE:-no}\"");
  EXPECT_TRUE(result.ok) << result.report;
  EXPECT_EQ(
    result.report,
    "args: check --file " + file_ + " easynav\nsaid: --of its own OFF\ndescribe: no\n");
}

TEST_F(SystemCheckTest, WhatDoesNotFitIsToldAsCromSaysIt)
{
  const auto result = check("echo x > \"$CROM_DESCRIBE\"", "echo '! nobody writes /scan'; exit 1");
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.report, "crom check: it ended with 1\n! nobody writes /scan\n");
}

TEST_F(SystemCheckTest, AProgramThatFailsIsNotAPass)
{
  const std::string fine = "echo x > \"$CROM_DESCRIBE\"";
  auto result = check("echo broken >&2; exit 3", "true");
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "could not describe itself: it ended with 3\nbroken")) <<
    result.report;
  result = check("true", "true");
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "it did not say what it declares")) << result.report;
  result = check("kill -SEGV $$", "true");
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "signal 11 ended it")) << result.report;
  result = check(fine, "kill -KILL $$");
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "crom check: signal 9 ended it")) << result.report;
}

TEST_F(SystemCheckTest, AProgramThatIsNotThereIsNotAPass)
{
  SystemCheckPrograms programs;
  programs.itself = {script("itself", "echo x > \"$CROM_DESCRIBE\"")};
  programs.crom = (dir_ / "no_crom").string();
  auto result = check_this_process(file_, "easynav", programs);
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "crom check: it cannot be run: ")) << result.report;
  programs.itself = {(dir_ / "nothing").string()};
  result = check_this_process(file_, "easynav", programs);
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "it cannot be run: ")) << result.report;
}

TEST_F(SystemCheckTest, WithoutASystemFileThereIsNothingToCheck)
{
  for (const auto & file : {std::string(), dir_.string(), (dir_ / "none").string()}) {
    const auto result = check_this_process(file, "easynav");
    EXPECT_FALSE(result.ok);
    EXPECT_EQ(result.report, "there is no system file " + file);
  }
}

TEST_F(SystemCheckTest, OneThatDoesNotEndIsEndedWithAllItStarted)
{
  const auto begin = std::chrono::steady_clock::now();
  const auto pids = (dir_ / "pids").string();
  const auto result = check(
    "sleep 60 & echo $! > " + pids + "; echo $$ >> " + pids + "; wait", "true", 500ms);
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "no answer in 500 ms")) << result.report;
  EXPECT_LT(std::chrono::steady_clock::now() - begin, 5s);
  std::ifstream in(pids);
  int ended = 0;
  for (pid_t pid; in >> pid; ++ended) {
    for (int i = 0; i < 200 && kill(pid, 0) == 0; ++i) {
      std::this_thread::sleep_for(10ms);
    }
    EXPECT_NE(kill(pid, 0), 0) << pid;
  }
  EXPECT_EQ(ended, 2);
}

TEST_F(SystemCheckTest, ALongReportOfAFailureKeepsItsEnd)
{
  const auto result = check(
    "echo x > \"$CROM_DESCRIBE\"",
    "i=0; while [ $i -lt 500 ]; do echo \"line $i\"; i=$((i+1)); done; exit 1");
  EXPECT_FALSE(result.ok);
  EXPECT_LT(result.report.size(), 2100u);
  EXPECT_TRUE(contains(result.report, "line 499\n")) << result.report;
  EXPECT_FALSE(contains(result.report, "line 1\n"));
}

// ---- EasyNav and the real crom

TEST_F(SystemCheckTest, TheRealEasyNavFitsWhenItsSystemSaysWhatIsOutside)
{
  SystemCheckPrograms programs;
  programs.itself = safe_command(file_);
  // The PLC is not in the file: nobody writes the safety channel.
  auto result = check_this_process(file_, "easynav", programs);
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "/easynav_safety_status")) << result.report;
  EXPECT_TRUE(contains(result.report, "nobody writes it")) << result.report;

  write(
    "robot.system.yaml", system_file("[/easynav_safety_status, /goal_pose]", "[/diagnostics]"));
  result = check_this_process(file_, "easynav", programs);
  EXPECT_TRUE(result.ok) << result.report;
  EXPECT_TRUE(contains(result.report, "crom check: 7 components in 1 process")) << result.report;

  // A process the system does not have.
  result = check_this_process(file_, "navigation", programs);
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(contains(result.report, "no process of the system is called navigation")) <<
    result.report;
}

TEST_F(SystemCheckTest, TheProgramDoesNotStartInSafetyModeIfItDoesNotFit)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  std::string line = "timeout -s KILL 60";
  for (const auto & word : safe_command(file_)) {
    line += " '" + word + "'";
  }
  const auto output = (dir_ / "output").string();
  const int status = std::system((line + " > " + output + " 2>&1").c_str());
  const auto said = contents(output);
  ASSERT_TRUE(WIFEXITED(status)) << said;
  EXPECT_EQ(WEXITSTATUS(status), 1) << said;
  EXPECT_TRUE(contains(said, "EasyNav does not fit in the system of the robot")) << said;
  EXPECT_TRUE(contains(said, "/easynav_safety_status")) << said;
}

// ---- In the run of EasyNav

TEST_F(SystemCheckTest, InSafetyModeNothingRunsWithoutACheckOrWithOneThatFails)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  Strings asked;
  for (const bool given : {false, true}) {
    SystemNode system(arguments(safe({"system_node:safety.system_process:=nav"})));
    if (given) {
      system.set_system_check(
        [&asked, &system](const std::string & file, const std::string & process) {
          EXPECT_EQ(system.state(), State::Inactive) << "configured, and not active yet";
          asked = {file, process};
          return SystemCheckResult{false, "! nobody writes /scan"};
        });
    }
    const auto result = system.run(5);
    EXPECT_FALSE(result.ok);
    EXPECT_TRUE(result.rt.stages.empty() || result.rt.stages[0].steps == 0u);
    EXPECT_EQ(system.state(), State::Finalized);
    EXPECT_EQ(
      result.reason, given ?
      "[safety.system_file] EasyNav does not fit in the system of the robot "
      "(robot.system.yaml):\n! nobody writes /scan" :
      "[safety.system_file] Nobody gave the check of the system");
  }
  EXPECT_EQ(asked, (Strings{"robot.system.yaml", "nav"}));
}

TEST_F(SystemCheckTest, OutsideTheSafetyModeNothingIsChecked)
{
  SystemNode system(arguments({"system_node:safety.system_file:=none.yaml"}));
  int checks = 0;
  system.set_system_check(
    [&checks](const std::string &, const std::string &) {
      ++checks;
      return SystemCheckResult{false, "no"};
    });
  const auto result = system.run(5);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(checks, 0);
}

TEST_F(SystemCheckTest, ItIsMadeOnceAndItsReportIsLogged)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  easynav::testing::LogCapture log;
  SystemNode system(arguments(safe()));
  int checks = 0;
  system.set_system_check(
    [&checks](const std::string &, const std::string &) {
      ++checks;
      return SystemCheckResult{true, "fine: 0 errors"};
    });
  const auto result = system.run(5);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(checks, 1);
  EXPECT_EQ(log.count({"EasyNav fits in the system of the robot", "fine: 0 errors"}, "INFO"), 1u);
}
