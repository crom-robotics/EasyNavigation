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
/// \brief The safety module of easynav_system, on its own: configuration fingerprint and
/// safety supervisor.

#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <optional>
#include <regex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/easynav_interfaces/msg/heartbeat.hpp"
#include "crom/easynav_interfaces/msg/safety_status.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/std_msgs/msg/string.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_system/RealTime.hpp"
#include "easynav_system/safety/ConfigurationFingerprint.hpp"
#include "easynav_system/safety/SafetySupervisor.hpp"

using namespace std::chrono_literals;
using easynav::NavState;
using easynav::safety::Nodes;
using easynav::safety::SafetySupervisor;
using easynav::testing::Parameters;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using crom::easynav_interfaces::msg::Heartbeat;
using crom::easynav_interfaces::msg::SafetyStatus;
using crom::nav_msgs::msg::Odometry;

namespace
{

// Sets an environment variable for the scope (or unsets it), then restores it.
class ScopedEnv
{
public:
  ScopedEnv(const std::string & name, const std::optional<std::string> & value)
  : name_(name)
  {
    if (const char * old = std::getenv(name.c_str())) {
      old_ = old;
    }
    if (value) {
      setenv(name.c_str(), value->c_str(), 1);
    } else {
      unsetenv(name.c_str());
    }
  }
  ~ScopedEnv()
  {
    if (old_) {
      setenv(name_.c_str(), old_->c_str(), 1);
    } else {
      unsetenv(name_.c_str());
    }
  }

private:
  std::string name_;
  std::optional<std::string> old_;
};

// A new, empty directory for this test.
std::filesystem::path scratch_dir(const std::string & name)
{
  const auto dir = std::filesystem::temp_directory_path() /
    ("easynav_safety_tests_" + std::to_string(getpid())) / name;
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  return dir;
}

std::string read(const std::string & path)
{
  std::ifstream file(path);
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

// A valid safety mode configuration of system_node.
Parameters safe()
{
  return Parameters().set("safety.mode", true).set("safety.plc_limits.max_linear_vel", 1.0)
         .set("safety.plc_limits.max_angular_vel", 2.0).set("safety.heartbeat.period", 0.1)
         .set("safety.status.timeout", 0.5)
         .set("safety.system_file", std::string("robot.system.yaml"));
}

const double kNaN = std::nan("");
const double kInf = std::numeric_limits<double>::infinity();

}  // namespace

class SafetyModuleTest : public ::testing::Test
{
protected:
  static crom::Component node(const std::string & name, const Parameters & parameters = {})
  {
    return crom::Component(name, "/", parameters.arguments());
  }

  // Whether a SystemNode-like node with \p parameters passes the supervisor's checks.
  static bool valid(const Parameters & parameters)
  {
    easynav::safety::SafetySupervisor supervisor;
    auto n = node("system_node", parameters);
    return supervisor.check_system(n);
  }

  // Whether this process may use real-time scheduling, as CROM gives it (with the memory
  // locked): the safety mode needs it.
  static bool real_time()
  {
    return easynav::check_real_time_priority(easynav::kRealTimePriority).empty() &&
           easynav::check_memory_lock().empty();
  }

  easynav::testing::Domain domain_;
  // Nothing is saved in the log directory of whoever runs the tests.
  ScopedEnv log_dir_ {"ROS_LOG_DIR", scratch_dir("log").string()};
};

// ─── ConfigurationFingerprint ───────────────────────────────────────────────────────────────

TEST_F(SafetyModuleTest, Sha256MatchesKnownVectors)
{
  EXPECT_EQ(
    easynav::safety::sha256_hex(""),
    "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(
    easynav::safety::sha256_hex("abc"),
    "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(
    easynav::safety::sha256_hex(std::string(1000, 'a')),
    "41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3");
}

TEST_F(SafetyModuleTest, DumpListsEveryParameterSortedByNodeAndName)
{
  auto b = node("b_node");
  b.param("zeta", 1);
  b.param("alpha.x", "text");
  auto a = node("a_node");
  a.param("speed", 0.5);

  const auto dump = easynav::safety::configuration_dump({{"b_node", &b}, {"a_node", &a}});
  const auto pos_a = dump.find("a_node/speed (double) = 0.5\n");
  const auto pos_alpha = dump.find("b_node/alpha.x (string) = \"text\"\n");
  const auto pos_zeta = dump.find("b_node/zeta (integer) = 1\n");
  ASSERT_NE(pos_a, std::string::npos) << dump;
  ASSERT_NE(pos_alpha, std::string::npos) << dump;
  ASSERT_NE(pos_zeta, std::string::npos) << dump;
  EXPECT_LT(pos_a, pos_alpha);
  EXPECT_LT(pos_alpha, pos_zeta);
}

TEST_F(SafetyModuleTest, DumpDoesNotDependOnDeclarationOrder)
{
  auto first = node("n1");
  first.param("x", 1.0);
  first.param("y", 2.0);
  auto second = node("n2");
  second.param("y", 2.0);
  second.param("x", 1.0);
  EXPECT_EQ(
    easynav::safety::configuration_dump({{"n", &first}}),
    easynav::safety::configuration_dump({{"n", &second}}));
}

TEST_F(SafetyModuleTest, TheSameConfigurationAlwaysGivesTheSameDump)
{
  auto n = node("n");
  n.param("x", 0.1);
  n.param("names", std::vector<std::string>{"a", "b"});
  const auto first = easynav::safety::configuration_dump({{"n", &n}});
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(easynav::safety::configuration_dump({{"n", &n}}), first) << "asked again";
  }
  auto same = node("n");
  same.param("names", std::vector<std::string>{"a", "b"});
  same.param("x", 0.1);
  EXPECT_EQ(easynav::safety::configuration_dump({{"n", &same}}), first) << "another node";
}

TEST_F(SafetyModuleTest, DifferentConfigurationsNeverGiveTheSameDump)
{
  using Declare = std::function<void (crom::Component &)>;
  using Strings = std::vector<std::string>;
  // Pairs that an untyped "name=value" text could not tell apart.
  struct Case
  {
    const char * what;
    Declare first;
    Declare second;
  };
  const std::vector<Case> cases {
    {"type", [](auto & n) {n.param("p", "1");}, [](auto & n) {n.param("p", 1);}},
    {"integer and double", [](auto & n) {n.param("p", 1);}, [](auto & n) {n.param("p", 1.0);}},
    {"bool and integer", [](auto & n) {n.param("p", true);}, [](auto & n) {n.param("p", 1);}},
    {"close doubles",
      [](auto & n) {n.param("p", 0.1234567);}, [](auto & n) {n.param("p", 0.1234568);}},
    {"the closest doubles",
      [](auto & n) {n.param("p", 1.0);},
      [](auto & n) {n.param("p", std::nextafter(1.0, 2.0));}},
    {"a newline faking a parameter",
      [](auto & n) {n.param("a", "x\"\nn/b (string) = \"y");},
      [](auto & n) {n.param("a", "x"); n.param("b", "y");}},
    {"a comma in a string array",
      [](auto & n) {n.param("p", Strings{"a, b"});}, [](auto & n) {
        n.param("p", Strings{"a", "b"});
      }},
    {"quotes in a string array",
      [](auto & n) {n.param("p", Strings{"a\", \"b"});},
      [](auto & n) {n.param("p", Strings{"a", "b"});}},
    {"empty string and empty list",
      [](auto & n) {n.param("p", "");}, [](auto & n) {n.param("p", Strings{});}},
    {"one more parameter",
      [](auto & n) {n.param("p", 1);}, [](auto & n) {n.param("p", 1); n.param("q", 1);}},
    {"the name", [](auto & n) {n.param("p", 1);}, [](auto & n) {n.param("q", 1);}},
    {"a list and its only element",
      [](auto & n) {n.param("p", std::vector<double>{1.0});}, [](auto & n) {n.param("p", 1.0);}},
  };
  for (const auto & c : cases) {
    auto first = node("n");
    c.first(first);
    auto second = node("n");
    c.second(second);
    const auto dump1 = easynav::safety::configuration_dump({{"n", &first}});
    const auto dump2 = easynav::safety::configuration_dump({{"n", &second}});
    EXPECT_NE(dump1, dump2) << c.what;
    EXPECT_NE(easynav::safety::sha256_hex(dump1), easynav::safety::sha256_hex(dump2)) << c.what;
  }

  // The same parameter in another node is another configuration.
  auto a = node("a");
  a.param("p", 1);
  auto b = node("b");
  b.param("p", 1);
  EXPECT_NE(
    easynav::safety::configuration_dump({{"a", &a}}),
    easynav::safety::configuration_dump({{"b", &b}}));
}

TEST_F(SafetyModuleTest, DumpIsReadable)
{
  auto n = node("n");
  n.param("d", 0.1);
  n.param("s", "say \"hi\"\n");
  n.param("l", std::vector<double>{1.5, -2.0});
  n.param("b", true);
  n.param("i", -3);
  n.param("flags", std::vector<bool>{true, false});
  n.param("counts", std::vector<std::int64_t>{1, 2});
  n.param("names", std::vector<std::string>{"a", "b c"});
  const auto dump = easynav::safety::configuration_dump({{"n", &n}});
  EXPECT_NE(dump.find("n/d (double) = 0.1\n"), std::string::npos) << dump;
  EXPECT_NE(dump.find("n/s (string) = \"say \\\"hi\\\"\\n\"\n"), std::string::npos) << dump;
  EXPECT_NE(dump.find("n/l (double_array) = [1.5, -2]\n"), std::string::npos) << dump;
  EXPECT_NE(dump.find("n/b (bool) = true\n"), std::string::npos) << dump;
  EXPECT_NE(dump.find("n/i (integer) = -3\n"), std::string::npos) << dump;
  EXPECT_NE(dump.find("n/flags (bool_array) = [true, false]\n"), std::string::npos) << dump;
  EXPECT_NE(dump.find("n/counts (integer_array) = [1, 2]\n"), std::string::npos) << dump;
  EXPECT_NE(dump.find("n/names (string_array) = [\"a\", \"b c\"]\n"), std::string::npos) << dump;
}

TEST_F(SafetyModuleTest, LoadedPluginsComeFromTheTypesParameters)
{
  auto n = node("controller_node");
  n.param("controller_types", std::vector<std::string>{"ctrl", "other"});
  n.param("ctrl.plugin", "pkg/Controller");
  n.param("other.plugin", "pkg/Other");
  n.param("unused.plugin", "pkg/Unused");  // Not listed: not loaded
  n.param("not_types", 3);
  n.param("text_types", "ctrl");  // Not a list of names

  const auto plugins = easynav::safety::loaded_plugins({{"controller_node", &n}});
  EXPECT_NE(plugins.find("controller_node: ctrl [pkg/Controller]"), std::string::npos) << plugins;
  EXPECT_NE(plugins.find("controller_node: other [pkg/Other]"), std::string::npos) << plugins;
  EXPECT_EQ(plugins.find("Unused"), std::string::npos) << plugins;

  // An alias with no plugin given is still told, and nothing breaks.
  auto none = node("planner_node");
  none.param("planner_types", std::vector<std::string>{"lost"});
  EXPECT_NE(
    easynav::safety::loaded_plugins({{"planner_node", &none}}).find("planner_node: lost []"),
    std::string::npos);
}

TEST_F(SafetyModuleTest, DumpFileNameIncludesTheNamespace)
{
  EXPECT_EQ(easynav::safety::dump_file_name("", "abc"), "easynav_configuration_abc.txt");
  EXPECT_EQ(easynav::safety::dump_file_name("/", "abc"), "easynav_configuration_abc.txt");
  EXPECT_EQ(
    easynav::safety::dump_file_name("/robot1", "abc"), "easynav_configuration_robot1_abc.txt");
  EXPECT_EQ(
    easynav::safety::dump_file_name("/fleet/robot1", "abc"),
    "easynav_configuration_fleet_robot1_abc.txt");
}

TEST_F(SafetyModuleTest, SaveDumpWritesOnceAndCreatesTheDirectories)
{
  namespace fs = std::filesystem;
  const auto dir = scratch_dir("save_dump");
  const auto path = (dir / "nested" / "dump.txt").string();

  EXPECT_EQ(easynav::safety::save_dump("a=1\n", path), "");
  EXPECT_EQ(read(path), "a=1\n");
  EXPECT_FALSE(fs::exists(path + ".tmp")) << "no temporary file left";

  // Already there (same hash, same contents): not written again.
  std::ofstream(path) << "edited";
  EXPECT_EQ(easynav::safety::save_dump("a=1\n", path), "");
  EXPECT_EQ(read(path), "edited");

  // A path that cannot be a file: the reason is returned.
  std::ofstream((dir / "a_file").string()) << "x";
  EXPECT_NE(easynav::safety::save_dump("a=1\n", (dir / "a_file" / "dump.txt").string()), "");
}

TEST_F(SafetyModuleTest, LogDirectoryFollowsRosLogDir)
{
  const auto dir = scratch_dir("log_dir").string();
  {
    ScopedEnv env("ROS_LOG_DIR", dir);
    EXPECT_EQ(easynav::safety::log_directory(), dir);
  }
  // Without it, as ROS: $ROS_HOME/log, else ~/.ros/log.
  ScopedEnv none("ROS_LOG_DIR", std::nullopt);
  {
    ScopedEnv home("ROS_HOME", dir);
    EXPECT_EQ(easynav::safety::log_directory(), dir + "/log");
  }
  ScopedEnv no_ros_home("ROS_HOME", std::nullopt);
  {
    ScopedEnv home("HOME", dir);
    EXPECT_EQ(easynav::safety::log_directory(), dir + "/.ros/log");
  }
  ScopedEnv no_home("HOME", std::nullopt);
  EXPECT_EQ(easynav::safety::log_directory(), "");
}

// ─── SafetySupervisor ───────────────────────────────────────────────────────────────────────

TEST_F(SafetyModuleTest, SupervisorChecksTheSafetyLimits)
{
  struct Case
  {
    Parameters params;
    bool valid;
  };
  const std::vector<Case> cases {
    {Parameters(), true},  // Not given, outside the safety mode: fine
    {Parameters().set("safety.plc_limits.max_linear_vel", -1.0), false},
    {Parameters().set("safety.plc_limits.max_angular_vel", -0.001), false},
    {Parameters().set("safety.plc_limits.max_angular_vel", kNaN), false},
    {Parameters().set("safety.plc_limits.max_linear_vel", kInf), false},
    {Parameters().set("safety.plc_limits.max_linear_vel", 0.0), true},
    {Parameters().set("safety.plc_limits.max_linear_vel", 1.0), true},  // One alone
    {Parameters().set("safety.mode", true), false},  // Required in safety.mode
    {Parameters().set("safety.mode", true).set("safety.plc_limits.max_linear_vel", 1.0), false},
    {safe(), true},
    {safe().set("use_real_time", false), false},
  };
  // The safety mode also needs real-time scheduling, checked on configure.
  for (size_t i = 0; i < cases.size(); ++i) {
    easynav::safety::SafetySupervisor supervisor;
    auto n = node("system_node", cases[i].params);
    const bool checked = supervisor.check_system(n);
    EXPECT_EQ(checked, cases[i].valid && (!supervisor.is_safety_mode() || real_time())) <<
      "case " << i;
  }
}

TEST_F(SafetyModuleTest, EveryInvalidParameterIsReportedAtOnce)
{
  easynav::testing::LogCapture log;
  EXPECT_FALSE(
    valid(
      Parameters().set("safety.plc_limits.max_linear_vel", -1.0)
      .set("safety.plc_limits.max_angular_vel", -2.0).set("safety.heartbeat.period", -0.1)
      .set("safety.status.timeout", -0.5).set("safety.max_pose_age", -1.0)));
  for (const std::string name : {"safety.plc_limits.max_linear_vel = -1.000000 (>= 0)",
      "safety.plc_limits.max_angular_vel = -2.000000 (>= 0)",
      "safety.heartbeat.period = -0.100000 (>= 0)", "safety.status.timeout = -0.500000 (>= 0)",
      "safety.max_pose_age = -1.000000 (>= 0)"})
  {
    EXPECT_EQ(log.count({"Invalid parameter: " + name}, "ERROR"), 1u) << name;
  }
}

TEST_F(SafetyModuleTest, SafetyModeSaysWhatItRequires)
{
  easynav::testing::LogCapture log;
  EXPECT_FALSE(valid(Parameters().set("safety.mode", true).set("use_real_time", false)));
  for (const std::string name : {
    "safety.plc_limits.max_linear_vel = 0.000000 (> 0, required in safety.mode)",
    "safety.plc_limits.max_angular_vel = 0.000000 (> 0, required in safety.mode)",
    "safety.heartbeat.period = 0.000000 (> 0, required in safety.mode)",
    "safety.status.timeout = 0.000000 (> 0, required in safety.mode)",
    "safety.system_file = \"\" (the system of the robot, required in safety.mode)",
    "use_real_time = false (required in safety.mode)"})
  {
    EXPECT_EQ(log.count({"Invalid parameter: " + name}, "ERROR"), 1u) << name;
  }
}

TEST_F(SafetyModuleTest, SafetyModeFailsToConfigureWithoutRealTimeScheduling)
{
  rlimit original {};
  ASSERT_EQ(getrlimit(RLIMIT_RTPRIO, &original), 0);
  rlimit none = original;
  none.rlim_cur = 0;  // Lowering the soft limit is always allowed.
  ASSERT_EQ(setrlimit(RLIMIT_RTPRIO, &none), 0);
  const bool privileged =
    easynav::check_real_time_priority(easynav::kRealTimePriority).empty();

  bool checked = true;
  size_t told = 0;
  if (!privileged) {
    easynav::testing::LogCapture log;
    checked = valid(safe());
    told = log.count({"Invalid parameter: safety.mode requires real-time scheduling"}, "ERROR");
  }
  ASSERT_EQ(setrlimit(RLIMIT_RTPRIO, &original), 0);
  if (privileged) {
    GTEST_SKIP() << "this process may use SCHED_FIFO whatever its RLIMIT_RTPRIO";
  }
  EXPECT_FALSE(checked);
  EXPECT_EQ(told, 1u);
}

TEST_F(SafetyModuleTest, SafetyModeFailsToConfigureWithAFiniteMemlockLimit)
{
  // Real time, in CROM, comes with the memory locked: no real time without it.
  rlimit original {};
  ASSERT_EQ(getrlimit(RLIMIT_MEMLOCK, &original), 0);
  rlimit finite = original;
  finite.rlim_cur = 64 * 1024;
  ASSERT_EQ(setrlimit(RLIMIT_MEMLOCK, &finite), 0);
  const bool checked = valid(safe());
  ASSERT_EQ(setrlimit(RLIMIT_MEMLOCK, &original), 0);
  EXPECT_FALSE(checked);
}

TEST_F(SafetyModuleTest, LockMemoryFailsToConfigureWithAFiniteMemlockLimit)
{
  rlimit original {};
  ASSERT_EQ(getrlimit(RLIMIT_MEMLOCK, &original), 0);
  rlimit finite = original;
  finite.rlim_cur = 64 * 1024;
  ASSERT_EQ(setrlimit(RLIMIT_MEMLOCK, &finite), 0);

  easynav::testing::LogCapture log;
  const bool checked = valid(Parameters().set("safety.lock_memory", true));
  const bool unasked = valid(Parameters());
  ASSERT_EQ(setrlimit(RLIMIT_MEMLOCK, &original), 0);
  EXPECT_FALSE(checked) << "in any mode";
  EXPECT_EQ(log.count({"Invalid parameter: safety.lock_memory: RLIMIT_MEMLOCK"}, "ERROR"), 1u);
  EXPECT_TRUE(unasked) << "not asked for, the limit does not matter";
}

TEST_F(SafetyModuleTest, MemoryLockIsRequestedIndependentlyOfTheSafetyMode)
{
  const bool memlock = easynav::check_memory_lock().empty();
  struct Case
  {
    bool mode;
    std::optional<bool> lock_memory;
  };
  for (const auto & c : std::vector<Case>{
    {false, std::nullopt}, {false, false}, {false, true}, {true, std::nullopt}, {true, false},
    {true, true}})
  {
    auto params = safe().set("safety.mode", c.mode);
    if (c.lock_memory) {
      params.set("safety.lock_memory", *c.lock_memory);
    }
    easynav::safety::SafetySupervisor supervisor;
    auto n = node("system_node", params);
    // Only what each one requires is checked.
    const bool expected =
      (!c.mode || real_time()) && (!c.lock_memory.value_or(false) || memlock);
    EXPECT_EQ(supervisor.check_system(n), expected);
    EXPECT_EQ(supervisor.is_safety_mode(), c.mode);
    EXPECT_EQ(supervisor.is_memory_lock_requested(), c.lock_memory.value_or(false)) <<
      "off by default, even in the safety mode";
  }
}

TEST_F(SafetyModuleTest, SupervisorChecksTheControllerAgainstTheSafetyLimits)
{
  easynav::safety::SafetySupervisor supervisor;
  auto n = node(
    "system_node", Parameters().set("safety.plc_limits.max_linear_vel", 0.5)
    .set("safety.plc_limits.max_angular_vel", 1.0).set("safety.heartbeat.period", 0.1)
    .set("safety.status.timeout", 0.5));
  ASSERT_TRUE(supervisor.check_system(n));

  auto check = [&](const Parameters & parameters) {
      easynav::ControllerNode controller(parameters.arguments());
      return supervisor.check_controller(controller);
    };
  EXPECT_TRUE(check(Parameters())) << "the default limits are within these";
  EXPECT_TRUE(check(Parameters().set("robot_limits.max_linear_vel", 0.5)));
  EXPECT_FALSE(check(Parameters().set("robot_limits.max_linear_vel", 0.6)));
  EXPECT_FALSE(check(Parameters().set("robot_limits.max_linear_vel", 0.5000001)));
  EXPECT_TRUE(check(Parameters().set("robot_limits.min_linear_vel", -0.5)));
  EXPECT_FALSE(check(Parameters().set("robot_limits.min_linear_vel", -0.6)));
  EXPECT_FALSE(check(Parameters().set("robot_limits.max_lateral_vel", 0.6)));
  EXPECT_TRUE(check(Parameters().set("robot_limits.max_vertical_vel", 0.5)));
  EXPECT_FALSE(check(Parameters().set("robot_limits.max_vertical_vel", 0.6)));
  EXPECT_TRUE(check(Parameters().set("robot_limits.max_angular_vel", 1.0)));
  EXPECT_FALSE(check(Parameters().set("robot_limits.max_angular_vel", 1.1)));
  EXPECT_TRUE(check(Parameters().set("cmd_vel_keepalive_period", 0.0))) << "not in safety mode";

  easynav::testing::LogCapture log;
  EXPECT_FALSE(
    check(
      Parameters().set("robot_limits.max_linear_vel", 0.6)
      .set("robot_limits.max_angular_vel", 1.5)));
  EXPECT_EQ(
    log.count(
      {"Invalid parameter: controller_node.robot_limits.max_linear_vel = 0.600000 exceeds "
        "system_node.safety.plc_limits.max_linear_vel = 0.500000"}, "ERROR"), 1u);
  EXPECT_EQ(
    log.count(
      {"Invalid parameter: controller_node.robot_limits.max_angular_vel = 1.500000 exceeds "
        "system_node.safety.plc_limits.max_angular_vel = 1.000000"}, "ERROR"), 1u) <<
    "both are told";
}

TEST_F(SafetyModuleTest, OnePlcLimitAloneChecksOnlyItsOwn)
{
  auto check = [&](const Parameters & system, const Parameters & of_controller) {
      easynav::safety::SafetySupervisor supervisor;
      auto n = node("system_node", system);
      EXPECT_TRUE(supervisor.check_system(n));
      easynav::ControllerNode controller(of_controller.arguments());
      return supervisor.check_controller(controller);
    };
  const auto fast = Parameters().set("robot_limits.max_linear_vel", 5.0)
    .set("robot_limits.max_angular_vel", 5.0);
  EXPECT_TRUE(check(Parameters(), fast)) << "no limits declared: nothing to exceed";
  EXPECT_FALSE(check(Parameters().set("safety.plc_limits.max_linear_vel", 1.0), fast));
  EXPECT_FALSE(check(Parameters().set("safety.plc_limits.max_angular_vel", 1.0), fast));
  EXPECT_TRUE(
    check(
      Parameters().set("safety.plc_limits.max_angular_vel", 1.0),
      Parameters().set("robot_limits.max_linear_vel", 5.0)));
}

TEST_F(SafetyModuleTest, SupervisorRequiresTheCommandGuardInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  easynav::safety::SafetySupervisor supervisor;
  auto n = node("system_node", safe());
  ASSERT_TRUE(supervisor.check_system(n));

  auto check = [&](const Parameters & parameters) {
      easynav::ControllerNode controller(parameters.arguments());
      return supervisor.check_controller(controller);
    };
  EXPECT_FALSE(check(Parameters()));  // No keepalive by default
  EXPECT_TRUE(check(Parameters().set("cmd_vel_keepalive_period", 0.1)));
  EXPECT_FALSE(check(Parameters().set("cmd_vel_keepalive_period", -0.1)));
  EXPECT_FALSE(check(Parameters().set("cmd_vel_keepalive_period", 0.1).set("cmd_timeout", 0.0)));

  easynav::testing::LogCapture log;
  EXPECT_FALSE(check(Parameters().set("cmd_timeout", 0.0)));
  EXPECT_EQ(
    log.count(
      {"Invalid parameter: controller_node.cmd_timeout must be > 0 in safety.mode"}, "ERROR"), 1u);
  EXPECT_EQ(
    log.count(
      {"Invalid parameter: controller_node.cmd_vel_keepalive_period must be > 0 in safety.mode"},
      "ERROR"), 1u);
}

// (Official: SupervisorFingerprintsAndFreezesOnlyInSafetyMode. Nothing is frozen in the port
// yet: reconfiguration requests are what the safety mode rejects.)
TEST_F(SafetyModuleTest, SupervisorFingerprintsAndRejectsReconfigurationOnlyInSafetyMode)
{
  for (const bool safety_mode : {false, true}) {
    if (safety_mode && !real_time()) {
      continue;  // The safety mode needs real-time scheduling, not allowed here.
    }
    easynav::safety::SafetySupervisor supervisor;
    auto n = node("system_node", safe().set("safety.mode", safety_mode));
    ASSERT_TRUE(supervisor.check_system(n));
    EXPECT_EQ(supervisor.is_safety_mode(), safety_mode);
    EXPECT_EQ(supervisor.get_configuration_hash(), "") << "before the first configure";

    easynav::NavState nav_state;
    auto view = nav_state.view("system_node");
    const Nodes nodes {{"system_node", &n}};
    supervisor.on_configured(nodes, view);
    const auto hash = supervisor.get_configuration_hash();
    EXPECT_TRUE(std::regex_match(hash, std::regex("[0-9a-f]{64}"))) << hash;
    EXPECT_EQ(hash, easynav::safety::sha256_hex(easynav::safety::configuration_dump(nodes)));
    auto reader = nav_state.view("reader");
    ASSERT_TRUE(reader.has("configuration_hash"));
    EXPECT_EQ(reader.get<std::string>("configuration_hash"), hash);

    easynav::testing::LogCapture log;
    EXPECT_EQ(supervisor.allows_reconfiguration("test"), !safety_mode) << safety_mode;
    EXPECT_EQ(
      log.count(
        {"[safety.mode] Reconfiguration rejected (test): the configuration is frozen"}, "ERROR"),
      safety_mode ? 1u : 0u);
  }
}

TEST_F(SafetyModuleTest, ReconfigurationIsAllowedUntilTheSafetyModeIsConfigured)
{
  easynav::safety::SafetySupervisor supervisor;
  EXPECT_TRUE(supervisor.allows_reconfiguration("before anything")) << "no safety mode yet";
  EXPECT_FALSE(supervisor.is_safety_mode());
  EXPECT_FALSE(supervisor.is_memory_lock_requested());

  // A safety mode that fails its checks is still the safety mode: nothing is reconfigured.
  auto n = node("system_node", Parameters().set("safety.mode", true));
  EXPECT_FALSE(supervisor.check_system(n));
  EXPECT_TRUE(supervisor.is_safety_mode());
  EXPECT_FALSE(supervisor.allows_reconfiguration("after a failed configure"));
}

TEST_F(SafetyModuleTest, TheFingerprintFollowsEveryConfigure)
{
  easynav::safety::SafetySupervisor supervisor;
  auto n = node("system_node");
  ASSERT_TRUE(supervisor.check_system(n));
  auto speed = n.param("speed", 0.5);
  easynav::NavState nav_state;
  auto view = nav_state.view("system_node");
  auto reader = nav_state.view("reader");
  const Nodes nodes {{"system_node", &n}};

  supervisor.on_configured(nodes, view);
  const auto first = supervisor.get_configuration_hash();
  supervisor.on_configured(nodes, view);
  EXPECT_EQ(supervisor.get_configuration_hash(), first) << "nothing changed";

  speed.set(0.6);
  supervisor.on_configured(nodes, view);
  const auto second = supervisor.get_configuration_hash();
  EXPECT_NE(second, first);
  reader.begin_cycle();
  EXPECT_EQ(reader.get<std::string>("configuration_hash"), second);

  speed.set(0.5);
  supervisor.on_configured(nodes, view);
  EXPECT_EQ(supervisor.get_configuration_hash(), first) << "back to the first values";
}

TEST_F(SafetyModuleTest, SupervisorSavesAndPublishesTheConfiguration)
{
  const auto dir = scratch_dir("supervisor");
  ScopedEnv env("ROS_LOG_DIR", dir.string());

  easynav::safety::SafetySupervisor supervisor;
  crom::Component n("system_node", "/robot7", Parameters().arguments());
  n.param("use_real_time", true);
  n.param("rt_freq", 200.0);
  ASSERT_TRUE(supervisor.check_system(n));

  easynav::NavState nav_state;
  auto view = nav_state.view("system_node");
  const Nodes nodes {{"system_node", &n}};
  easynav::testing::LogCapture log;
  supervisor.on_configured(nodes, view);
  const auto hash = supervisor.get_configuration_hash();
  const auto dump = easynav::safety::configuration_dump(nodes);
  EXPECT_NE(dump.find("system_node/safety.mode (bool) = false\n"), std::string::npos) << dump;

  // Saved in the log directory, named after the namespace and the hash.
  const auto path = (dir / ("easynav_configuration_robot7_" + hash + ".txt")).string();
  EXPECT_EQ(read(path), dump);
  const std::string told = "Configuration SHA-256: " + hash + " (" + path + "). Plugins:";
  EXPECT_EQ(log.count({told}, "INFO"), 1u);
  EXPECT_EQ(log.count({"[safety.mode]"}, ""), 0u) << "not in safety mode";

  // Published latched: a subscriber that comes later still gets it.
  crom::Component listener("configuration_listener", "/robot7", Parameters().arguments());
  auto in = listener.connect_in<crom::std_msgs::msg::String>("easynav_configuration");
  const auto * received = in.get();
  ASSERT_NE(received, nullptr);
  EXPECT_EQ(received->data, "# SHA-256: " + hash + "\n" + dump);
}

TEST_F(SafetyModuleTest, AConfigurationThatCannotBeSavedIsStillFingerprinted)
{
  const auto dir = scratch_dir("unwritable");
  std::ofstream((dir / "a_file").string()) << "x";
  ScopedEnv env("ROS_LOG_DIR", (dir / "a_file").string());

  easynav::safety::SafetySupervisor supervisor;
  auto n = node("system_node");
  ASSERT_TRUE(supervisor.check_system(n));
  easynav::NavState nav_state;
  auto view = nav_state.view("system_node");
  easynav::testing::LogCapture log;
  supervisor.on_configured({{"system_node", &n}}, view);
  EXPECT_EQ(supervisor.get_configuration_hash().size(), 64u);
  EXPECT_TRUE(view.has("configuration_hash"));
  EXPECT_EQ(log.count({"Unable to save the configuration in"}, "WARN"), 1u);
}

// ─── Parameters checked here, acted on by what comes with them ──────────────────────────────

TEST_F(SafetyModuleTest, HeartbeatAndRtMonitorParametersAreChecked)
{
  const std::vector<std::pair<double, bool>> periods {
    {-0.1, false}, {kNaN, false}, {kInf, false}, {-kInf, false},
    {0.0, true},  // Off, outside the safety mode
    {0.1, true}, {86400.0, true}, {86400.5, false}, {1e300, false}};
  for (const auto & [period, expected] : periods) {
    EXPECT_EQ(valid(Parameters().set("safety.heartbeat.period", period)), expected) << period;
  }

  const std::vector<std::pair<double, bool>> factors {
    {1.0, false}, {0.5, false}, {0.0, false}, {-2.0, false}, {kNaN, false}, {kInf, false},
    {1.01, true}, {2.0, true}, {1000.0, true}, {1000.5, false}};
  for (const auto & [factor, expected] : factors) {
    EXPECT_EQ(
      valid(Parameters().set("safety.rt_monitor.max_period_factor", factor)), expected) << factor;
  }

  // CROM looks back at 64 cycles at most.
  const std::vector<std::pair<int, bool>> late_cycles {
    {0, false}, {-1, false}, {1, true}, {10, true}, {64, true}, {65, false}, {1000000, false}};
  for (const auto & [cycles, expected] : late_cycles) {
    EXPECT_EQ(
      valid(Parameters().set("safety.rt_monitor.max_late_cycles", cycles)), expected) << cycles;
  }

  struct Window
  {
    int max_late_cycles;
    int window;
    bool valid;
  };
  // 0: as many as max_late_cycles (in a row); otherwise no fewer, and 64 at most.
  for (const auto & [cycles, window, expected] : std::vector<Window> {
    {10, 0, true}, {10, 10, true}, {10, 11, true}, {10, 64, true}, {10, 65, false},
    {10, 9, false}, {10, 1, false}, {10, -1, false}, {1, 1, true}, {64, 64, true},
    {64, 63, false}, {3, 5, true}})
  {
    EXPECT_EQ(
      valid(
        Parameters().set("safety.rt_monitor.max_late_cycles", cycles)
        .set("safety.rt_monitor.window", window)), expected) << cycles << " in " << window;
  }
}

TEST_F(SafetyModuleTest, EachInvalidRtMonitorParameterSaysWhatItAdmits)
{
  easynav::testing::LogCapture log;
  EXPECT_FALSE(
    valid(
      Parameters().set("safety.heartbeat.period", 90000.0)
      .set("safety.rt_monitor.max_period_factor", 1.0)
      .set("safety.rt_monitor.max_late_cycles", 65).set("safety.rt_monitor.window", 3)));
  for (const std::string said : {
    "safety.heartbeat.period = 90000.000000 (at most a day)",
    "safety.rt_monitor.max_period_factor = 1.000000 (> 1, at most 1000)",
    "safety.rt_monitor.max_late_cycles = 65 (from 1 to 64)",
    "safety.rt_monitor.window = 3 (0: as many as max_late_cycles; or from max_late_cycles "
    "to 64)"})
  {
    EXPECT_EQ(log.count({"Invalid parameter: " + said}, "ERROR"), 1u) << said;
  }
}

TEST_F(SafetyModuleTest, TheHeartbeatIsRequiredInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  EXPECT_TRUE(valid(safe()));
  EXPECT_FALSE(valid(safe().set("safety.heartbeat.period", 0.0)));
  EXPECT_FALSE(
    valid(
      Parameters().set("safety.mode", true).set("safety.plc_limits.max_linear_vel", 1.0)
      .set("safety.plc_limits.max_angular_vel", 1.0).set("safety.status.timeout", 0.5)));
}

TEST_F(SafetyModuleTest, SafetyStatusTimeoutIsChecked)
{
  const std::vector<std::pair<double, bool>> cases {
    {-0.1, false}, {kNaN, false}, {kInf, false},
    {0.0, true},  // Off, outside the safety mode
    {0.5, true}};
  for (const auto & [timeout, expected] : cases) {
    EXPECT_EQ(valid(Parameters().set("safety.status.timeout", timeout)), expected) << timeout;
  }
}

TEST_F(SafetyModuleTest, TheSafetyStatusIsRequiredInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  EXPECT_FALSE(valid(safe().set("safety.status.timeout", 0.0)));
  EXPECT_FALSE(
    valid(
      Parameters().set("safety.mode", true).set("safety.plc_limits.max_linear_vel", 1.0)
      .set("safety.plc_limits.max_angular_vel", 1.0).set("safety.heartbeat.period", 0.1)));
}

TEST_F(SafetyModuleTest, MaxPoseAgeIsChecked)
{
  const std::vector<std::pair<double, bool>> cases {
    {-0.1, false}, {kNaN, false}, {kInf, false}, {0.0, true}, {0.5, true}};
  for (const auto & [age, expected] : cases) {
    EXPECT_EQ(valid(Parameters().set("safety.max_pose_age", age)), expected) << age;
  }
}

TEST_F(SafetyModuleTest, AParameterOfAnotherTypeIsInvalidNotFatal)
{
  easynav::testing::LogCapture log;
  EXPECT_FALSE(valid(Parameters().set("safety.mode", "yes")));
  EXPECT_FALSE(valid(Parameters().set("safety.plc_limits.max_linear_vel", "fast")));
  EXPECT_EQ(log.count({"Invalid parameter: safety.mode ("}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"Invalid parameter: safety.plc_limits.max_linear_vel ("}, "ERROR"), 1u);
}

// ─── What runs in the real-time loop: the age of the robot pose, the heartbeat ───────────────

namespace
{

// An instant of the domain to count from: any will do, the supervisor only compares.
const crom::Time kStart = crom::Time::from_nanoseconds(1'000'000'000'000);

crom::Duration ns(std::int64_t n) {return crom::Duration::from_nanoseconds(n);}

// A supervisor that checked a SystemNode-like node, and the navigation state it works on,
// with the views of who writes there: the system (the supervisor) and the localizer.
struct Supervised
{
  explicit Supervised(const Parameters & parameters = {})
  : node("system_node", "/", parameters.arguments()), valid(supervisor.check_system(node))
  {
    if (valid) {
      supervisor.on_configured({{"system_node", &node}}, system);
      supervisor.on_activate();
    }
  }

  // The first stage of a real-time cycle at `now`.
  void cycle(crom::Time now)
  {
    system.begin_cycle();
    supervisor.cycle_rt(system, now);
  }

  // A real-time cycle, with what CROM counts of its loop so far.
  bool watch(std::uint64_t late, std::uint64_t skipped)
  {
    system.begin_cycle();
    return supervisor.watch_rt_loop(system, late, skipped);
  }

  // The real-time loop ended: why, and what CROM counted of it. What the supervisor answers.
  std::string ended(
    crom::Stop stop, std::uint64_t late = 0, std::uint64_t skipped = 0, std::uint64_t steps = 100)
  {
    crom::RunReport rt;
    rt.stop = stop;
    rt.steps = steps;
    rt.deadline_misses = late;
    rt.skipped = skipped;
    system.begin_cycle();
    return supervisor.on_rt_loop_ended(system, rt);
  }

  // The localizer leaves a pose stamped `stamp`.
  void pose(crom::Time stamp, const Odometry & at = Odometry())
  {
    Odometry odom = at;
    odom.header.stamp = easynav::to_stamp(stamp);
    localizer.set("robot_pose", odom);
  }

  // A cycle at `now` with a pose `age` old.
  void cycle_with_pose(crom::Time now, crom::Duration age)
  {
    pose(now - age);
    cycle(now);
  }

  std::optional<DiagnosticStatus> diagnostic(const std::string & name)
  {
    reader.begin_cycle();
    if (!reader.has("diagnostics." + name)) {return std::nullopt;}
    return reader.get<DiagnosticStatus>("diagnostics." + name);
  }

  // Whether motion is inhibited; nothing while nobody said.
  std::optional<bool> inhibited()
  {
    reader.begin_cycle();
    if (!reader.has(easynav::kInhibitMotionKey)) {return std::nullopt;}
    return reader.get<bool>(easynav::kInhibitMotionKey);
  }

  easynav::SafetyChannelState channel_state()
  {
    reader.begin_cycle();
    return reader.get<easynav::SafetyChannelState>(easynav::kSafetyStatusKey);
  }

  bool in_diagnostics(const std::string & name)
  {
    reader.begin_cycle();
    const auto keys = reader.get_group_keys("diagnostics");
    return std::find(keys.begin(), keys.end(), "diagnostics." + name) != keys.end();
  }

  crom::Component node;
  SafetySupervisor supervisor;
  NavState state;
  NavState system {state.view("system_node")};
  NavState localizer {state.view("localizer_node")};
  NavState reader {state.view("test")};
  bool valid;
};

// Who listens to the heartbeat: every one it was sent since it last listened, in order (the
// last ones are kept for it: sixteen at least).
struct Plc
{
  std::vector<Heartbeat> & listen()
  {
    in.drain([this](const Heartbeat & beat, const crom::SampleInfo &) {beats.push_back(beat);});
    return beats;
  }

  crom::Component node {"plc", "/", Parameters().arguments()};
  crom::In<Heartbeat> in {node.connect_in<Heartbeat>("/easynav_heartbeat")};
  std::vector<Heartbeat> beats;
};

// Runs `step` as a stage of a real-time loop of `hz`, every `period`, for `cycles` cycles
// of the loop: as SystemNode runs the heartbeat.
template<typename Step>
crom::SequenceReport in_a_loop(
  crom::Component & node, double hz, std::uint64_t cycles, std::chrono::nanoseconds period,
  Step && step)
{
  auto schedule = crom::Schedule::hz(hz);
  schedule.max_cycles(cycles).handle_signals(false);
  crom::Loop rt("rt", schedule);
  rt.add(node, step).cycle("heartbeat").every(period);
  return crom::run(
    node, {}, {&rt}, crom::State::Active, [](crom::Transition) {return true;}).loops.at(0);
}

}  // namespace

TEST_F(SafetyModuleTest, HeartbeatIsPublishedAtItsPeriodFromTheRtCycle)
{
  Supervised s(Parameters().set("safety.heartbeat.period", 0.05));
  ASSERT_TRUE(s.valid);
  ASSERT_TRUE(s.supervisor.heartbeat_period().has_value());
  EXPECT_EQ(*s.supervisor.heartbeat_period(), 50ms) << "the rate of its stage";
  Plc plc;
  EXPECT_EQ(s.node.topic_watch("/easynav_heartbeat").look().writers, 1u);

  // 1 s of 200 Hz cycles: a heartbeat every 50 ms, the first one right away.
  const auto start = std::chrono::steady_clock::now();
  const auto report = in_a_loop(
    s.node, 200.0, 200, *s.supervisor.heartbeat_period(),
    [&](crom::Cycle & cycle) {
      s.supervisor.beat(cycle.now());
      plc.listen();
    });
  const double seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  const auto & received = plc.listen();
  // (On a loaded machine cycles are skipped, never the instants of the heartbeat.)
  const auto expected = static_cast<std::size_t>(seconds / 0.05);
  EXPECT_EQ(report.stages.at(0).steps, received.size());
  EXPECT_GE(received.size(), 20u);
  EXPECT_LE(received.size(), expected + 1);
  for (std::size_t i = 0; i < received.size(); ++i) {
    EXPECT_EQ(received[i].sequence, i + 1) << "consecutive, no gaps";
    EXPECT_EQ(received[i].rt_status, Heartbeat::RT_OK);
    EXPECT_EQ(received[i].late_cycles, 0u);
    EXPECT_FALSE(received[i].safety_mode);
    EXPECT_EQ(received[i].configuration_hash, s.supervisor.get_configuration_hash());
    EXPECT_EQ(received[i].configuration_hash.size(), 64u);
    if (i > 0) {
      const auto gap = easynav::to_time(received[i].header.stamp) -
        easynav::to_time(received[i - 1].header.stamp);
      EXPECT_GE(gap, ns(45'000'000)) << "stamped with the time of its cycle: " << i;
    }
  }
}

TEST_F(SafetyModuleTest, NoHeartbeatIfItsPeriodIsZero)
{
  Supervised s;
  ASSERT_TRUE(s.valid);
  EXPECT_FALSE(s.supervisor.heartbeat_period().has_value()) << "no stage for it";
  EXPECT_EQ(s.node.topic_watch("/easynav_heartbeat").look().writers, 0u);
  Plc plc;
  // Asked all the same, it does nothing.
  s.supervisor.beat(kStart);
  s.supervisor.beat(kStart + ns(1));
  EXPECT_TRUE(plc.listen().empty());
}

// (Official: the QoS of the publisher promised a deadline of two periods.)
TEST_F(SafetyModuleTest, AHeartbeatIsGoodForTwoPeriods)
{
  Supervised s(Parameters().set("safety.heartbeat.period", 0.05));
  ASSERT_TRUE(s.valid);
  crom::Component plc("plc", "/", Parameters().arguments());
  auto in = plc.connect_in<Heartbeat>("/easynav_heartbeat");
  EXPECT_EQ(in.get(), nullptr) << "none yet";

  s.supervisor.beat(kStart);
  const auto sent = std::chrono::steady_clock::now();
  const Heartbeat * beat = in.get();
  if (std::chrono::steady_clock::now() - sent < 90ms) {
    ASSERT_NE(beat, nullptr);
    EXPECT_EQ(beat->sequence, 1u);
  }
  // Nobody says another: who reads it has none any more.
  std::this_thread::sleep_for(120ms);
  EXPECT_EQ(in.get(), nullptr) << "older than two periods";

  s.supervisor.beat(kStart + ns(1));
  if (const Heartbeat * again = in.get()) {
    EXPECT_EQ(again->sequence, 2u);
  }
}

TEST_F(SafetyModuleTest, AReaderThatLooksNowAndThenFindsNoGapInTheLastHeartbeats)
{
  Supervised s(Parameters().set("safety.heartbeat.period", 30.0));
  ASSERT_TRUE(s.valid);
  Plc plc;
  crom::Time now = kStart;
  for (int i = 0; i < 10; ++i) {
    s.supervisor.beat(now = now + ns(1));
  }
  ASSERT_EQ(plc.listen().size(), 10u);
  for (std::size_t i = 0; i < 10; ++i) {
    EXPECT_EQ(plc.beats[i].sequence, i + 1);
  }
  // It looks again much later: the last one and (at least) the sixteen before it, in order.
  plc.beats.clear();
  for (int i = 0; i < 40; ++i) {
    s.supervisor.beat(now = now + ns(1));
  }
  const auto found = plc.listen().size();
  ASSERT_GE(found, 17u);
  EXPECT_EQ(plc.beats.back().sequence, 50u);
  for (std::size_t i = 1; i < found; ++i) {
    EXPECT_EQ(plc.beats[i].sequence, plc.beats[i - 1].sequence + 1) << "no gap";
  }
  EXPECT_EQ(plc.listen().size(), found) << "nothing new, nothing again";
}

TEST_F(SafetyModuleTest, TheHeartbeatFollowsEveryConfigure)
{
  Supervised s(Parameters().set("safety.heartbeat.period", 30.0));
  ASSERT_TRUE(s.valid);
  Plc plc;
  s.supervisor.beat(kStart);
  const auto first_hash = s.supervisor.get_configuration_hash();

  // Turned off: nothing more, and no stage for it.
  s.node.param("safety.heartbeat.period", 0.0).set(0.0);
  ASSERT_TRUE(s.supervisor.check_system(s.node));
  s.supervisor.on_configured({{"system_node", &s.node}}, s.system);
  s.supervisor.on_activate();
  EXPECT_FALSE(s.supervisor.heartbeat_period().has_value());
  s.supervisor.beat(kStart + ns(1));

  // On again with another period: it goes on counting, with the new fingerprint.
  s.node.param("safety.heartbeat.period", 0.0).set(25.0);
  ASSERT_TRUE(s.supervisor.check_system(s.node));
  s.supervisor.on_configured({{"system_node", &s.node}}, s.system);
  s.supervisor.on_activate();
  ASSERT_TRUE(s.supervisor.heartbeat_period().has_value());
  EXPECT_EQ(*s.supervisor.heartbeat_period(), 25s);
  s.supervisor.beat(kStart + ns(2));

  const auto & received = plc.listen();
  ASSERT_EQ(received.size(), 2u);
  EXPECT_EQ(received[0].sequence, 1u);
  EXPECT_EQ(received[0].configuration_hash, first_hash);
  EXPECT_EQ(received[1].sequence, 2u) << "a gap would mean lost heartbeats";
  EXPECT_NE(received[1].configuration_hash, first_hash);
  EXPECT_EQ(received[1].configuration_hash, s.supervisor.get_configuration_hash());
  EXPECT_EQ(easynav::to_time(received[1].header.stamp), kStart + ns(2));
}

TEST_F(SafetyModuleTest, AnInvalidHeartbeatPeriodLeavesNoHeartbeat)
{
  for (const double period : {-0.1, kInf, 90000.0}) {
    Supervised s(Parameters().set("safety.heartbeat.period", period));
    EXPECT_FALSE(s.valid) << period;
    EXPECT_FALSE(s.supervisor.heartbeat_period().has_value()) << period;
    EXPECT_NO_THROW(s.supervisor.beat(kStart)) << period;
  }
}

// ─── Late real-time cycles: CROM counts them and reacts, the supervisor tells ────────────────

TEST_F(SafetyModuleTest, TheRtDeadlineAndTheReactionAreWhatTheParametersSay)
{
  {
    Supervised s;
    ASSERT_TRUE(s.valid);
    EXPECT_EQ(s.supervisor.rt_deadline(5ms), 10ms) << "two periods by default";
    EXPECT_EQ(s.supervisor.max_late_cycles(), 10u);
    EXPECT_EQ(s.supervisor.late_cycles_window(), 10u) << "in a row by default";
  }
  struct Case
  {
    double factor;
    int max_late_cycles;
    int window;
    std::chrono::nanoseconds deadline_of_10ms;
    std::uint32_t expected_window;
  };
  for (const auto & c : std::vector<Case> {
    {1.5, 1, 0, 15ms, 1}, {3.0, 3, 0, 30ms, 3}, {2.0, 3, 5, 20ms, 5}, {1.01, 64, 0, 10100us, 64},
    {1000.0, 1, 64, 10s, 64}, {2.5, 7, 7, 25ms, 7}})
  {
    Supervised s(
      Parameters().set("safety.rt_monitor.max_period_factor", c.factor)
      .set("safety.rt_monitor.max_late_cycles", c.max_late_cycles)
      .set("safety.rt_monitor.window", c.window));
    ASSERT_TRUE(s.valid) << c.factor;
    EXPECT_EQ(s.supervisor.rt_deadline(10ms), c.deadline_of_10ms) << c.factor;
    EXPECT_EQ(s.supervisor.max_late_cycles(), static_cast<std::uint32_t>(c.max_late_cycles));
    EXPECT_EQ(s.supervisor.late_cycles_window(), c.expected_window);
    // CROM takes them as they are.
    auto schedule = crom::Schedule::hz(100.0);
    EXPECT_NO_THROW(
      schedule.deadline(s.supervisor.rt_deadline(schedule.period()))
      .on_miss(
        crom::Miss::Stop, s.supervisor.max_late_cycles(), s.supervisor.late_cycles_window()));
  }
  // Refused, they still leave something CROM takes: nothing throws later.
  Supervised bad(
    Parameters().set("safety.rt_monitor.max_period_factor", -1.0)
    .set("safety.rt_monitor.max_late_cycles", 100).set("safety.rt_monitor.window", 200));
  EXPECT_FALSE(bad.valid);
  auto schedule = crom::Schedule::hz(100.0);
  EXPECT_NO_THROW(
    schedule.deadline(bad.supervisor.rt_deadline(schedule.period()))
    .on_miss(
      crom::Miss::Stop, bad.supervisor.max_late_cycles(), bad.supervisor.late_cycles_window()));
  EXPECT_EQ(bad.supervisor.rt_deadline(10ms), 20ms);
}

// The reaction of CROM for real: a loop with the deadline and the reaction the supervisor
// gives ends when its cycles are late, and the supervisor tells why EasyNav must stop.
TEST_F(SafetyModuleTest, ALoopWithItsDeadlineAndReactionEndsWhenItsCyclesAreLate)
{
  Supervised s(
    Parameters().set("safety.rt_monitor.max_late_cycles", 2)
    .set("safety.rt_monitor.max_period_factor", 2.0));
  ASSERT_TRUE(s.valid);
  // 20 Hz: late above 100 ms, so that the load of the machine never makes a cycle late.
  const auto run = [&](std::chrono::milliseconds blocked_from_the_tenth, std::uint64_t cycles) {
      auto schedule = crom::Schedule::hz(20.0);
      schedule.max_cycles(cycles).handle_signals(false)
      .deadline(s.supervisor.rt_deadline(schedule.period()))
      .on_miss(
        crom::Miss::Stop, s.supervisor.max_late_cycles(), s.supervisor.late_cycles_window());
      crom::Loop rt("rt", schedule);
      crom::Component looper("looper", "/", Parameters().arguments());
      rt.add(
        looper, [&](crom::Cycle & cycle) {
          if (cycle.number() >= 10) {std::this_thread::sleep_for(blocked_from_the_tenth);}
        })
      .cycle("work");
      return crom::run(
        looper, {}, {&rt}, crom::State::Active, [](crom::Transition) {return true;}).loops.at(0);
    };

  // On time: it runs to its end, and there is nothing to tell.
  {
    const auto report = run(0ms, 20);
    EXPECT_EQ(report.whole.stop, crom::Stop::MaxCycles);
    EXPECT_EQ(report.whole.deadline_misses, 0u);
    s.system.begin_cycle();
    EXPECT_EQ(s.supervisor.on_rt_loop_ended(s.system, report.whole), "");
    EXPECT_FALSE(s.diagnostic("rt_cycle"));
  }

  // Every cycle from the tenth takes three periods: two in a row, and CROM ends it.
  const auto report = run(150ms, 1000);
  EXPECT_EQ(report.whole.stop, crom::Stop::DeadlineMissed);
  EXPECT_EQ(report.whole.steps, 11u) << "the tenth and the eleventh were late";
  EXPECT_EQ(report.whole.deadline_misses, 2u);
  EXPECT_GE(report.whole.skipped, 2u);
  s.system.begin_cycle();
  const auto failure = s.supervisor.on_rt_loop_ended(s.system, report.whole);
  EXPECT_NE(failure.find("2 of the last 2 real-time cycles ended late"), std::string::npos) <<
    failure;
  ASSERT_TRUE(s.diagnostic("rt_cycle"));
  EXPECT_EQ(s.diagnostic("rt_cycle")->level, DiagnosticStatus::ERROR);
}

// CROM says the late cycles itself while the loop runs, now and then: the supervisor says
// them once, when it ends, and nothing of a loop that was on time.
TEST_F(SafetyModuleTest, RtLogsDoNotFollowEverySingleLateCycle)
{
  Supervised s(Parameters().set("safety.rt_monitor.max_late_cycles", 3));
  ASSERT_TRUE(s.valid);
  easynav::testing::LogCapture log;
  const auto said = [&] {return log.count({"eal-time cycles"}, "");};

  EXPECT_EQ(s.ended(crom::Stop::Shutdown), "");
  EXPECT_EQ(s.ended(crom::Stop::MaxCycles, 0, 12), "") << "slower, but none late";
  EXPECT_EQ(said(), 0u) << "nothing to log while all is fine";

  // A run with twenty late cycles, none in a row: one line for all of them.
  EXPECT_EQ(s.ended(crom::Stop::Shutdown, 20, 40, 500), "");
  EXPECT_EQ(said(), 1u);
  EXPECT_EQ(
    log.count(
      {"Real-time cycles ended late, more than 2 periods after starting (20 late and 40 "
        "skipped of 500 in this run)"}, "WARN"), 1u);

  // The next run is on time: said once, and no more while it stays so.
  EXPECT_EQ(s.ended(crom::Stop::Shutdown), "");
  EXPECT_EQ(s.ended(crom::Stop::Shutdown), "");
  EXPECT_EQ(s.ended(crom::Stop::Together, 0, 3), "");
  EXPECT_EQ(log.count({"Real-time cycles on time"}, "INFO"), 1u);
  EXPECT_EQ(said(), 2u);

  // They stop EasyNav: an ERROR, once.
  EXPECT_FALSE(s.ended(crom::Stop::DeadlineMissed, 24, 4).empty());
  EXPECT_EQ(log.count({"3 of the last 3 real-time cycles ended late"}, "ERROR"), 1u);
  EXPECT_EQ(said(), 3u);
}

// (Official: the diagnostic followed RtMonitor cycle by cycle. CROM counts the cycles now,
// and gives a program what it counted when the loop ends.)
TEST_F(SafetyModuleTest, RtDiagnosticFollowsTheMonitorOutsideSafetyMode)
{
  Supervised s(Parameters().set("safety.rt_monitor.max_late_cycles", 3));
  ASSERT_TRUE(s.valid);
  EXPECT_EQ(s.supervisor.rt_status(), nullptr);
  EXPECT_EQ(s.ended(crom::Stop::Shutdown), "");
  EXPECT_EQ(s.ended(crom::Stop::MaxCycles, 0, 7), "");
  EXPECT_FALSE(s.diagnostic("rt_cycle")) << "nothing to report while all is fine";
  EXPECT_FALSE(s.in_diagnostics("rt_cycle"));
  EXPECT_EQ(s.supervisor.rt_status(), nullptr);

  // One cycle of the run ended late.
  EXPECT_EQ(s.ended(crom::Stop::Shutdown, 1, 2, 300), "") << "only reported";
  auto status = s.diagnostic("rt_cycle");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::WARN);
  EXPECT_EQ(status->name, "rt_cycle");
  EXPECT_EQ(status->hardware_id, "system_node");
  EXPECT_EQ(
    status->message,
    "Real-time cycles ended late, more than 2 periods after starting (1 late and 2 skipped of "
    "300 in this run)");
  ASSERT_EQ(status->values.size(), 2u);
  EXPECT_EQ(status->values[0].key, "late_cycles");
  EXPECT_EQ(status->values[0].value, "1");
  EXPECT_EQ(status->values[1].key, "skipped_cycles");
  EXPECT_EQ(status->values[1].value, "2");
  EXPECT_TRUE(s.in_diagnostics("rt_cycle"));
  ASSERT_NE(s.supervisor.rt_status(), nullptr);
  EXPECT_EQ(*s.supervisor.rt_status(), *status) << "what goes on 'diagnostics' too";

  // Many more, far beyond what would stop it in safety mode: still a WARN, only reported.
  EXPECT_EQ(s.ended(crom::Stop::Shutdown, 40, 90, 1000), "");
  status = s.diagnostic("rt_cycle");
  EXPECT_EQ(status->level, DiagnosticStatus::WARN) <<
    "a WARN: outside safety mode EasyNav goes on";
  EXPECT_NE(status->message.find("(40 late and 90 skipped of 1000 in this run)"),
    std::string::npos) << status->message;
  EXPECT_EQ(status->values[0].value, "40");

  // A run on time: said, once.
  const auto written = s.reader.changes("diagnostics.rt_cycle");
  EXPECT_EQ(s.ended(crom::Stop::Shutdown), "");
  status = s.diagnostic("rt_cycle");
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->message, "Real-time cycles on time");
  EXPECT_EQ(status->values[0].value, "0");
  EXPECT_EQ(s.reader.changes("diagnostics.rt_cycle"), written + 1);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(s.ended(crom::Stop::Shutdown, 0, i), "");
  }
  s.reader.begin_cycle();
  EXPECT_EQ(s.reader.changes("diagnostics.rt_cycle"), written + 1) << "not written again";

  // And late again.
  EXPECT_EQ(s.ended(crom::Stop::Shutdown, 2), "");
  EXPECT_EQ(s.diagnostic("rt_cycle")->level, DiagnosticStatus::WARN);
}

TEST_F(SafetyModuleTest, TooManyLateRtCyclesStopEasyNavInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  Supervised s(safe().set("safety.rt_monitor.max_late_cycles", 2));
  ASSERT_TRUE(s.valid);
  easynav::testing::LogCapture log;

  // Whatever else ends the loop does not stop EasyNav: one late cycle is tolerated.
  for (const auto stop : {crom::Stop::Step, crom::Stop::Shutdown, crom::Stop::MaxCycles,
      crom::Stop::Finalized, crom::Stop::Stale, crom::Stop::Together, crom::Stop::DaemonLost,
      crom::Stop::Allocated})
  {
    EXPECT_EQ(s.ended(stop, 1), "") << static_cast<int>(stop);
    EXPECT_EQ(s.diagnostic("rt_cycle")->level, DiagnosticStatus::WARN);
  }

  // CROM ended it for its late cycles: EasyNav must stop, and why.
  const auto failure = s.ended(crom::Stop::DeadlineMissed, 2, 5, 40);
  EXPECT_EQ(
    failure,
    "[safety.mode] 2 of the last 2 real-time cycles ended late, more than 2 periods after "
    "starting (2 late and 5 skipped of 40 in this run)");
  EXPECT_NE(failure.find("late"), std::string::npos);
  const auto status = s.diagnostic("rt_cycle");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status->hardware_id, "system_node");
  EXPECT_EQ("[safety.mode] " + status->message, failure);
  EXPECT_EQ(status->values[0].value, "2");
  EXPECT_EQ(status->values[1].value, "5");
  EXPECT_TRUE(s.in_diagnostics("rt_cycle"));
  EXPECT_EQ(log.count({"2 of the last 2 real-time cycles ended late"}, "ERROR"), 1u);

  // Started again (e.g. after a restart), a run on time says it is over.
  s.supervisor.on_activate();
  EXPECT_EQ(s.ended(crom::Stop::Shutdown), "");
  EXPECT_EQ(s.diagnostic("rt_cycle")->level, DiagnosticStatus::OK);
  // And it stops again as many times as it happens.
  EXPECT_FALSE(s.ended(crom::Stop::DeadlineMissed, 2).empty());
  EXPECT_EQ(s.diagnostic("rt_cycle")->level, DiagnosticStatus::ERROR);
}

TEST_F(SafetyModuleTest, ALoopEndedByItsLateCyclesIsToldInAnyMode)
{
  // Outside safety mode CROM is not asked to stop; were it to, it is still said, plainly.
  Supervised s(
    Parameters().set("safety.rt_monitor.max_late_cycles", 4).set("safety.rt_monitor.window", 9)
    .set("safety.rt_monitor.max_period_factor", 1.5));
  ASSERT_TRUE(s.valid);
  EXPECT_EQ(
    s.ended(crom::Stop::DeadlineMissed, 12, 0, 30),
    "4 of the last 9 real-time cycles ended late, more than 1.5 periods after starting "
    "(12 late and 0 skipped of 30 in this run)");
  EXPECT_EQ(s.diagnostic("rt_cycle")->level, DiagnosticStatus::ERROR);
}

TEST_F(SafetyModuleTest, TheLastHeartbeatSaysThatLateCyclesStoppedEasyNavAndTheNextRunStartsAfresh)
{
  // (A period long enough for every heartbeat to be still good when the test reads them.)
  Supervised s(
    Parameters().set("safety.heartbeat.period", 30.0)
    .set("safety.rt_monitor.max_late_cycles", 2));
  ASSERT_TRUE(s.valid);
  Plc plc;
  const auto beat = [&] {s.supervisor.beat(kStart);};

  beat();
  // A run that had late cycles, but ended for another reason: nobody beats for it.
  EXPECT_EQ(s.ended(crom::Stop::Shutdown, 3), "");
  beat();
  // One they stopped: its last heartbeat says it.
  EXPECT_FALSE(s.ended(crom::Stop::DeadlineMissed, 5).empty());
  s.supervisor.on_activate();
  beat();

  const auto & received = plc.listen();
  const std::vector<std::pair<std::uint8_t, std::uint64_t>> wanted {
    {Heartbeat::RT_OK, 0}, {Heartbeat::RT_OK, 0}, {Heartbeat::RT_ERROR, 5}, {Heartbeat::RT_OK, 0}};
  ASSERT_EQ(received.size(), wanted.size());
  for (std::size_t i = 0; i < wanted.size(); ++i) {
    EXPECT_EQ(received[i].sequence, i + 1);
    EXPECT_EQ(received[i].rt_status, wanted[i].first) << i;
    EXPECT_EQ(received[i].late_cycles, wanted[i].second) << i;
    EXPECT_FALSE(received[i].safety_mode);
  }
}

TEST_F(SafetyModuleTest, TheHeartbeatCarriesTheRtStatus)
{
  Supervised s(
    Parameters().set("safety.heartbeat.period", 30.0)
    .set("safety.rt_monitor.max_late_cycles", 2));
  ASSERT_TRUE(s.valid);
  Plc plc;
  crom::Time now = kStart;
  const auto beat = [&] {s.supervisor.beat(now = now + ns(1'000'000));};

  for (const std::uint64_t late : {0, 1, 2, 2}) {  // OK, LATE, ERROR, OK
    s.watch(late, 0);
    beat();
  }
  // A late cycle between two heartbeats is told in the next, also if it was not the last.
  s.watch(3, 0);
  s.watch(3, 0);
  beat();
  s.watch(3, 2);
  beat();
  // Too many too; and two that are not in a row are not.
  s.watch(4, 2);
  s.watch(5, 2);
  s.watch(5, 2);
  beat();
  s.watch(6, 2);
  beat();
  // Another run counts from zero: fewer than before are not late cycles.
  s.watch(0, 0);
  beat();
  // Activated again, what came before does not count.
  s.watch(1, 0);
  s.supervisor.on_activate();
  s.watch(2, 0);
  beat();

  const auto & received = plc.listen();
  const std::vector<std::pair<std::uint8_t, std::uint64_t>> wanted {
    {Heartbeat::RT_OK, 0}, {Heartbeat::RT_LATE, 1}, {Heartbeat::RT_ERROR, 2},
    {Heartbeat::RT_OK, 2}, {Heartbeat::RT_LATE, 3}, {Heartbeat::RT_OK, 3},
    {Heartbeat::RT_ERROR, 5}, {Heartbeat::RT_LATE, 6}, {Heartbeat::RT_OK, 0},
    {Heartbeat::RT_LATE, 2}};
  ASSERT_EQ(received.size(), wanted.size());
  for (std::size_t i = 0; i < wanted.size(); ++i) {
    EXPECT_EQ(received[i].rt_status, wanted[i].first) << i;
    EXPECT_EQ(received[i].late_cycles, wanted[i].second) << i;
  }
}

TEST_F(SafetyModuleTest, TheHeartbeatCountsTheLateCyclesAmongTheLastOfTheWindow)
{
  // Three of the last five.
  Supervised s(
    Parameters().set("safety.heartbeat.period", 30.0)
    .set("safety.rt_monitor.max_late_cycles", 3).set("safety.rt_monitor.window", 5));
  ASSERT_TRUE(s.valid);
  Plc plc;
  std::vector<std::uint8_t> wanted;
  std::uint64_t counted = 0;
  const auto cycle = [&](bool late, std::uint8_t status) {
      s.watch(counted += late, 0);
      s.supervisor.beat(kStart);
      wanted.push_back(status);
    };
  cycle(true, Heartbeat::RT_LATE);
  cycle(false, Heartbeat::RT_OK);
  cycle(true, Heartbeat::RT_LATE);
  cycle(false, Heartbeat::RT_OK);
  cycle(true, Heartbeat::RT_ERROR);
  cycle(false, Heartbeat::RT_OK);
  cycle(true, Heartbeat::RT_ERROR);
  cycle(false, Heartbeat::RT_OK);
  cycle(false, Heartbeat::RT_OK);
  cycle(true, Heartbeat::RT_LATE);

  const auto & received = plc.listen();
  ASSERT_EQ(received.size(), wanted.size());
  for (std::size_t i = 0; i < wanted.size(); ++i) {
    EXPECT_EQ(received[i].rt_status, wanted[i]) << i;
  }
}

TEST_F(SafetyModuleTest, TheRtDiagnosticFollowsTheLoopWhileItRunsAndTellsOnlyChanges)
{
  Supervised s;
  ASSERT_TRUE(s.valid);
  const auto watch = [&](std::uint64_t late, std::uint64_t skipped) {
      return s.watch(late, skipped);
    };
  EXPECT_FALSE(watch(0, 0));
  EXPECT_FALSE(watch(0, 3)) << "skipped, but none late";
  EXPECT_FALSE(s.diagnostic("rt_cycle")) << "nothing to report while all is fine";
  EXPECT_EQ(s.supervisor.rt_status(), nullptr);

  EXPECT_TRUE(watch(1, 3));
  auto status = s.diagnostic("rt_cycle");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::WARN);
  EXPECT_EQ(
    status->message, "A real-time cycle ended late, more than 2 periods after starting (1 late "
    "and 3 skipped so far)");
  EXPECT_TRUE(s.in_diagnostics("rt_cycle"));
  EXPECT_EQ(*s.supervisor.rt_status(), *status) << "what goes on 'diagnostics' too";
  EXPECT_FALSE(watch(2, 3)) << "still late: said already";

  EXPECT_TRUE(watch(2, 3)) << "on time again";
  status = s.diagnostic("rt_cycle");
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->message, "Real-time cycles on time");
  EXPECT_FALSE(watch(2, 3));
  EXPECT_TRUE(watch(3, 3)) << "late again";
  EXPECT_EQ(s.diagnostic("rt_cycle")->level, DiagnosticStatus::WARN);
}

TEST_F(SafetyModuleTest, TheRateOfTheHeartbeatIsThatOfItsPeriodOrOneThatNeverBothers)
{
  Supervised off;
  ASSERT_TRUE(off.valid);
  EXPECT_FALSE(off.supervisor.heartbeat_period());
  EXPECT_GT(off.supervisor.heartbeat_rate(), 0.0) << "a rate CROM takes";
  EXPECT_LE(off.supervisor.heartbeat_rate(), 0.01);
  Supervised on(Parameters().set("safety.heartbeat.period", 0.25));
  ASSERT_TRUE(on.valid);
  EXPECT_DOUBLE_EQ(on.supervisor.heartbeat_rate(), 4.0);
}

TEST_F(SafetyModuleTest, TheHeartbeatSaysTheSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  Supervised s(safe());
  ASSERT_TRUE(s.valid);
  Plc plc;
  s.supervisor.beat(kStart);
  const auto & received = plc.listen();
  ASSERT_EQ(received.size(), 1u);
  EXPECT_TRUE(received[0].safety_mode);
  EXPECT_EQ(received[0].configuration_hash, s.supervisor.get_configuration_hash());
  EXPECT_EQ(*s.supervisor.heartbeat_period(), 100ms);
}

// ─── The safety channel ──────────────────────────────────────────────────────────────────────

namespace
{

// The safety channel (a safety PLC, a scanner...), as the integrator publishes it.
struct Channel
{
  explicit Channel(const crom::Options & options = crom::Options())
  : out(node.connect_out<SafetyStatus>("/easynav_safety_status", options)) {}

  crom::Component node {"safety_channel", "/", Parameters().arguments()};
  crom::Out<SafetyStatus> out;
};

SafetyStatus slow_field(double linear, double angular)
{
  SafetyStatus status;
  status.speed_limited = true;
  status.max_linear_vel = linear;
  status.max_angular_vel = angular;
  status.active_field = "slow";
  return status;
}

}  // namespace

TEST_F(SafetyModuleTest, WithoutSafetyStatusThereIsNoRestriction)
{
  Supervised s;
  ASSERT_TRUE(s.valid);
  EXPECT_FALSE(s.supervisor.is_safety_status_enabled());
  EXPECT_EQ(s.channel_state(), easynav::SafetyChannelState());
  Channel channel;
  EXPECT_EQ(channel.out.readers(), 0u) << "nobody listens";
  SafetyStatus stop;
  stop.protective_stop = true;
  channel.out.set(stop);

  s.cycle(crom::now());
  EXPECT_EQ(s.channel_state(), easynav::SafetyChannelState());
  EXPECT_FALSE(s.diagnostic("safety_status")) << "nothing to report";
  EXPECT_EQ(s.supervisor.channel_status(), nullptr);
}

TEST_F(SafetyModuleTest, TheSafetyChannelStateIsWrittenEveryRtCycleAndReportedOnChanges)
{
  Supervised s(Parameters().set("safety.status.timeout", 0.2));
  ASSERT_TRUE(s.valid);
  EXPECT_TRUE(s.supervisor.is_safety_status_enabled());
  EXPECT_TRUE(s.channel_state().protective_stop) << "a stop until the first status";
  Channel channel;
  easynav::testing::LogCapture log;

  // No status yet: stopped, an ERROR.
  s.cycle(crom::now());
  EXPECT_TRUE(s.channel_state().status_lost);
  ASSERT_TRUE(s.diagnostic("safety_status"));
  EXPECT_EQ(s.diagnostic("safety_status")->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(s.diagnostic("safety_status")->name, "safety_status");
  EXPECT_EQ(s.diagnostic("safety_status")->hardware_id, "system_node");
  EXPECT_EQ(
    s.diagnostic("safety_status")->message,
    "No safety status received on easynav_safety_status: robot stopped");
  EXPECT_TRUE(s.diagnostic("safety_status")->values.empty());
  EXPECT_TRUE(s.in_diagnostics("safety_status"));

  // A speed limit, in the field "slow".
  auto msg = slow_field(0.3, 0.6);
  channel.out.set(msg);
  crom::Time now = crom::now();
  s.cycle(now);
  const auto state = s.channel_state();
  EXPECT_FALSE(state.protective_stop);
  EXPECT_DOUBLE_EQ(state.max_linear_vel, 0.3);
  EXPECT_DOUBLE_EQ(state.max_angular_vel, 0.6);
  auto diagnostic = s.diagnostic("safety_status").value();
  EXPECT_EQ(diagnostic.level, DiagnosticStatus::OK);
  EXPECT_EQ(
    diagnostic.message, "Safety channel: no stop, speed limited to 0.3 m/s, 0.6 rad/s");
  ASSERT_EQ(diagnostic.values.size(), 2u);
  EXPECT_EQ(diagnostic.values[0].key, "active_field");
  EXPECT_EQ(diagnostic.values[0].value, "slow");
  EXPECT_EQ(diagnostic.values[1].key, "muting");
  EXPECT_EQ(diagnostic.values[1].value, "false");

  // Unchanged: written in every cycle, not reported again.
  const auto changes = [&](const std::string & key) {
      s.reader.begin_cycle();
      return s.reader.changes(key);
    };
  const auto written = changes(easynav::kSafetyStatusKey);
  const auto reported = changes("diagnostics.safety_status");
  for (int i = 0; i < 5; ++i) {
    channel.out.set(msg);
    s.cycle(now = crom::now());
  }
  EXPECT_EQ(changes(easynav::kSafetyStatusKey), written + 5);
  EXPECT_EQ(changes("diagnostics.safety_status"), reported);

  // A protective stop: a WARN (EasyNav does not end for it).
  msg.protective_stop = true;
  msg.muting = true;
  channel.out.set(msg);
  s.cycle(now = crom::now());
  EXPECT_TRUE(s.channel_state().protective_stop);
  EXPECT_FALSE(s.channel_state().status_lost);
  diagnostic = s.diagnostic("safety_status").value();
  EXPECT_EQ(diagnostic.level, DiagnosticStatus::WARN);
  EXPECT_EQ(
    diagnostic.message,
    "Protective stop by the safety channel, speed limited to 0.3 m/s, 0.6 rad/s");
  EXPECT_EQ(diagnostic.values[1].value, "true");

  // Silent for longer than the timeout: lost.
  s.cycle(now = now + 250ms);
  EXPECT_TRUE(s.channel_state().status_lost);
  diagnostic = s.diagnostic("safety_status").value();
  EXPECT_EQ(diagnostic.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnostic.message, "No safety status for more than 0.2 s: robot stopped");
  EXPECT_EQ(diagnostic.values[0].value, "slow") << "the last one known";

  // Invalid: still stopped, with the reason.
  msg.protective_stop = false;
  msg.max_linear_vel = -1.0;
  channel.out.set(msg);
  s.cycle(now);
  EXPECT_TRUE(s.channel_state().protective_stop);
  diagnostic = s.diagnostic("safety_status").value();
  EXPECT_EQ(diagnostic.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    diagnostic.message,
    "Invalid safety status (max_linear_vel = -1 (speed_limited: >= 0)): robot stopped");

  // Each change is in the log once, at its level.
  EXPECT_EQ(log.count({"No safety status received"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"Safety channel: no stop"}, "INFO"), 1u);
  EXPECT_EQ(log.count({"Protective stop by the safety channel"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"No safety status for more than"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"Invalid safety status"}, "ERROR"), 1u);
}

TEST_F(SafetyModuleTest, DisablingTheSafetyStatusOnReconfigureLiftsItsRestrictions)
{
  Supervised s(Parameters().set("safety.status.timeout", 0.2));
  ASSERT_TRUE(s.valid);
  ASSERT_TRUE(s.channel_state().protective_stop);
  s.cycle(crom::now());
  ASSERT_EQ(s.diagnostic("safety_status")->level, DiagnosticStatus::ERROR);

  s.node.param("safety.status.timeout", 0.0).set(0.0);
  ASSERT_TRUE(s.supervisor.check_system(s.node));
  EXPECT_FALSE(s.supervisor.is_safety_status_enabled());
  s.supervisor.on_configured({{"system_node", &s.node}}, s.system);
  EXPECT_EQ(s.channel_state(), easynav::SafetyChannelState());

  // Nor is its error left behind: said once, for whoever acts on the diagnostics.
  s.supervisor.on_activate();
  s.system.begin_cycle();
  EXPECT_TRUE(s.supervisor.cycle_rt(s.system, crom::now()));
  EXPECT_EQ(s.diagnostic("safety_status")->level, DiagnosticStatus::OK);
  EXPECT_EQ(s.diagnostic("safety_status")->message, "Safety channel: not used");
  EXPECT_TRUE(s.diagnostic("safety_status")->values.empty());
  s.system.begin_cycle();
  EXPECT_FALSE(s.supervisor.cycle_rt(s.system, crom::now()));
  EXPECT_EQ(s.channel_state(), easynav::SafetyChannelState());

  // Turned on again: a stop until its first status, and told.
  s.node.param("safety.status.timeout", 0.0).set(0.2);
  ASSERT_TRUE(s.supervisor.check_system(s.node));
  s.supervisor.on_configured({{"system_node", &s.node}}, s.system);
  EXPECT_TRUE(s.channel_state().status_lost);
  s.supervisor.on_activate();
  s.cycle(crom::now());
  EXPECT_EQ(s.diagnostic("safety_status")->level, DiagnosticStatus::ERROR);
}

TEST_F(SafetyModuleTest, AStatusIsGoodUpToTheTimeoutExactlyByWhenItWasPublished)
{
  Supervised s(Parameters().set("safety.status.timeout", 0.05));
  ASSERT_TRUE(s.valid);
  Channel channel;
  crom::Component other("other", "/", Parameters().arguments());
  auto reader = other.connect_in<SafetyStatus>("/easynav_safety_status");
  channel.out.set(SafetyStatus());
  ASSERT_NE(reader.get(), nullptr);
  const crom::Time sent = reader.info()->stamp;
  s.cycle(sent);
  EXPECT_FALSE(s.channel_state().protective_stop);
  s.cycle(sent + 50ms);
  EXPECT_FALSE(s.channel_state().protective_stop) << "exactly at the timeout";
  s.cycle(sent + 50ms + ns(1));
  EXPECT_TRUE(s.channel_state().status_lost);
}

TEST_F(SafetyModuleTest, TheStampInTheHeaderOfTheStatusIsNotLookedAt)
{
  // The clock of the PLC may be anywhere: what counts is when CROM got it.
  Supervised s(Parameters().set("safety.status.timeout", 0.2));
  ASSERT_TRUE(s.valid);
  Channel channel;
  for (const auto shift : {-1h, 1h}) {
    SafetyStatus status;
    status.header.stamp = easynav::to_stamp(crom::now() + shift);
    channel.out.set(status);
    const auto now = crom::now();
    s.cycle(now);
    EXPECT_FALSE(s.channel_state().protective_stop);
    s.cycle(now + 250ms);
    EXPECT_TRUE(s.channel_state().status_lost) << "nor does it give it more time";
  }
}

TEST_F(SafetyModuleTest, AStatusLeftByAChannelThatIsNotPublishingAnyMoreIsNotGood)
{
  // EasyNav starts long after the last status: it is there, and it is old.
  Channel channel;
  channel.out.set(SafetyStatus());
  const auto sent = crom::now();
  Supervised s(Parameters().set("safety.status.timeout", 0.2));
  ASSERT_TRUE(s.valid);
  s.cycle(sent + 1h);
  EXPECT_TRUE(s.channel_state().protective_stop);
  EXPECT_EQ(
    s.diagnostic("safety_status")->message, "No safety status for more than 0.2 s: robot stopped");
}

TEST_F(SafetyModuleTest, AStatusItsPublisherSaysIsNotGoodAnyMoreIsLostBeforeTheTimeout)
{
  // Each status good for 30 ms, by its publisher ("valid_for"); the timeout is a minute.
  crom::Options options;
  options.valid_for = 30ms;
  Channel channel(options);
  Supervised s(Parameters().set("safety.status.timeout", 60.0));
  ASSERT_TRUE(s.valid);
  for (int round = 0; round < 2; ++round) {
    channel.out.set(SafetyStatus());
    s.cycle(crom::now());
    ASSERT_FALSE(s.channel_state().protective_stop) << round;
    std::this_thread::sleep_for(40ms);
    s.cycle(crom::now());
    EXPECT_TRUE(s.channel_state().status_lost) << round;
  }
}

TEST_F(SafetyModuleTest, AStatusThatCannotBeReadIsAStopAndNothingElse)
{
  crom::Component broken("broken_channel", "/", Parameters().arguments());
  auto raw = broken.connect_out_generic("/easynav_safety_status", SafetyStatus::TYPE);
  Supervised s(Parameters().set("safety.status.timeout", 0.2));
  ASSERT_TRUE(s.valid);
  const std::vector<std::uint8_t> cut {0, 1, 0, 0, 7};
  raw.set(cut.data(), cut.size());
  for (int i = 0; i < 3; ++i) {
    s.cycle(crom::now());
    EXPECT_TRUE(s.channel_state().protective_stop);
    EXPECT_EQ(s.diagnostic("safety_status")->level, DiagnosticStatus::ERROR);
    EXPECT_NE(
      s.diagnostic("safety_status")->message.find("Invalid safety status (it cannot be read: "),
      std::string::npos) << s.diagnostic("safety_status")->message;
  }
  // A good one afterwards is as any other.
  Channel channel;
  channel.out.set(SafetyStatus());
  s.cycle(crom::now());
  EXPECT_FALSE(s.channel_state().protective_stop);
}

TEST_F(SafetyModuleTest, WhatIsSaidOfTheChannelIsToldAgainOnEachActivation)
{
  Supervised s(Parameters().set("safety.status.timeout", 60.0));
  ASSERT_TRUE(s.valid);
  Channel channel;
  channel.out.set(SafetyStatus());
  easynav::testing::LogCapture log;
  const auto cycle = [&] {
      s.system.begin_cycle();
      return s.supervisor.cycle_rt(s.system, crom::now());
    };
  EXPECT_TRUE(cycle());
  EXPECT_FALSE(cycle());
  s.supervisor.on_activate();
  EXPECT_TRUE(cycle()) << "the same, told again";
  EXPECT_FALSE(cycle());
  EXPECT_EQ(log.count({"Safety channel: no stop"}, "INFO"), 2u);
  ASSERT_NE(s.supervisor.statuses()[0], nullptr);
  EXPECT_EQ(*s.supervisor.statuses()[0], *s.diagnostic("safety_status"));
  EXPECT_EQ(s.supervisor.statuses()[1], nullptr) << "nothing said of the pose";
  EXPECT_EQ(s.supervisor.statuses()[2], nullptr) << "nor of the loop";
}

// ─── The age of the robot pose ───────────────────────────────────────────────────────────────

TEST_F(SafetyModuleTest, AnOldRobotPoseIsAnErrorOutsideSafetyModeButDoesNotStopTheRobot)
{
  Supervised s(Parameters().set("safety.max_pose_age", 0.5));
  ASSERT_TRUE(s.valid);
  easynav::testing::LogCapture log;

  s.cycle_with_pose(kStart, 100ms);
  EXPECT_FALSE(s.diagnostic("robot_pose")) << "nothing to report until something goes wrong";
  EXPECT_FALSE(s.in_diagnostics("robot_pose"));

  s.cycle_with_pose(kStart + ns(1), 600ms);
  auto status = s.diagnostic("robot_pose");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status->name, "robot_pose");
  EXPECT_EQ(status->hardware_id, "system_node");
  EXPECT_EQ(status->message, "robot_pose is 0.6 s old (safety.max_pose_age: 0.5 s)");
  EXPECT_TRUE(s.in_diagnostics("robot_pose"));
  EXPECT_FALSE(s.inhibited().has_value()) << "only in safety mode";
  EXPECT_EQ(log.count({"robot_pose is 0.6 s old"}, "ERROR"), 1u);

  s.cycle_with_pose(kStart + ns(2), 0ms);
  status = s.diagnostic("robot_pose");
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->message, "robot_pose up to date");
  EXPECT_FALSE(s.inhibited().has_value());
  EXPECT_EQ(log.count({"robot_pose up to date"}, "INFO"), 1u);
}

TEST_F(SafetyModuleTest, TheSupervisorSaysWhenWhatItReportsOfThePoseChanges)
{
  Supervised s(Parameters().set("safety.max_pose_age", 0.5));
  ASSERT_TRUE(s.valid);
  const auto changed = [&](crom::Time now, crom::Duration age) {
      s.pose(now - age);
      s.system.begin_cycle();
      return s.supervisor.cycle_rt(s.system, now);
    };
  EXPECT_EQ(s.supervisor.pose_status(), nullptr);
  EXPECT_FALSE(changed(kStart, 100ms));
  EXPECT_EQ(s.supervisor.pose_status(), nullptr) << "nothing said yet";
  EXPECT_TRUE(changed(kStart + ns(1), 600ms));
  ASSERT_NE(s.supervisor.pose_status(), nullptr);
  EXPECT_EQ(*s.supervisor.pose_status(), *s.diagnostic("robot_pose"));
  EXPECT_EQ(s.supervisor.pose_status()->level, DiagnosticStatus::ERROR);
  EXPECT_FALSE(changed(kStart + ns(2), 700ms));
  EXPECT_FALSE(changed(kStart + ns(3), 800ms));
  EXPECT_TRUE(changed(kStart + ns(4), 0ms));
  EXPECT_EQ(s.supervisor.pose_status()->level, DiagnosticStatus::OK);
  EXPECT_EQ(*s.supervisor.pose_status(), *s.diagnostic("robot_pose"));
  EXPECT_FALSE(changed(kStart + ns(5), 0ms));
  // Activated again: it starts over, with nothing said.
  s.supervisor.on_activate();
  EXPECT_EQ(s.supervisor.pose_status(), nullptr);
  EXPECT_FALSE(changed(kStart + ns(6), 0ms));
  EXPECT_TRUE(changed(kStart + ns(7), 10s));
}

TEST_F(SafetyModuleTest, TheRobotPoseAgeIsReportedOnlyOnChanges)
{
  Supervised s(Parameters().set("safety.max_pose_age", 0.5));
  ASSERT_TRUE(s.valid);
  easynav::testing::LogCapture log;
  const auto changes = [&] {
      s.reader.begin_cycle();
      return s.reader.changes("diagnostics.robot_pose");
    };

  crom::Time now = kStart;
  s.cycle_with_pose(now, 600ms);
  const auto written = changes();
  // Older and older, for many cycles: the same thing, said once.
  for (int i = 0; i < 50; ++i) {
    s.cycle(now = now + ns(10'000'000));
  }
  EXPECT_EQ(changes(), written);
  EXPECT_EQ(
    s.diagnostic("robot_pose")->message, "robot_pose is 0.6 s old (safety.max_pose_age: 0.5 s)");
  EXPECT_EQ(log.count({"robot_pose is"}, "ERROR"), 1u);

  s.supervisor.on_activate();  // Starts over: reported again, as it is now.
  s.cycle(now);
  EXPECT_EQ(changes(), written + 1);
  EXPECT_EQ(
    s.diagnostic("robot_pose")->message, "robot_pose is 1.1 s old (safety.max_pose_age: 0.5 s)");
  EXPECT_EQ(log.count({"robot_pose is"}, "ERROR"), 2u);

  // Usable for many cycles: said once too.
  for (int i = 0; i < 50; ++i) {
    s.cycle_with_pose(now = now + ns(10'000'000), 1ms);
  }
  EXPECT_EQ(changes(), written + 2);
  EXPECT_EQ(log.count({"robot_pose up to date"}, "INFO"), 1u);

  // Activated again with a usable pose: nothing to report.
  s.supervisor.on_activate();
  s.cycle_with_pose(now, 1ms);
  EXPECT_EQ(changes(), written + 2);
}

TEST_F(SafetyModuleTest, NoRobotPoseOrNotLocalizedYetOrOffIsNotChecked)
{
  {
    Supervised s(Parameters().set("safety.max_pose_age", 0.5));
    ASSERT_TRUE(s.valid);
    s.cycle(kStart);  // No robot_pose.
    EXPECT_FALSE(s.diagnostic("robot_pose"));
    s.localizer.set("robot_pose", Odometry());  // Stamp 0: not localized yet.
    s.cycle(kStart + ns(1));
    s.cycle(kStart + crom::Duration(std::chrono::hours(1)));
    EXPECT_FALSE(s.diagnostic("robot_pose"));
    EXPECT_FALSE(s.inhibited().has_value());
    // Nor is it looked at whether it is finite: there is no pose to speak of.
    Odometry nowhere;
    nowhere.pose.pose.position.x = kNaN;
    s.localizer.set("robot_pose", nowhere);
    s.cycle(kStart + ns(2));
    EXPECT_FALSE(s.diagnostic("robot_pose"));
  }
  {
    Supervised s(Parameters().set("safety.max_pose_age", 0.0));
    ASSERT_TRUE(s.valid);
    s.cycle_with_pose(kStart, 10s);
    EXPECT_FALSE(s.diagnostic("robot_pose")) << "off";
    Odometry nowhere;
    nowhere.pose.pose.position.x = kNaN;
    s.pose(kStart, nowhere);
    s.cycle(kStart);
    EXPECT_FALSE(s.diagnostic("robot_pose")) << "off, whatever the pose";
    EXPECT_FALSE(s.inhibited().has_value());
  }
}

TEST_F(SafetyModuleTest, TheRobotPoseIsUsableUpToItsMaximumAgeExactly)
{
  Supervised s(Parameters().set("safety.max_pose_age", 0.05));
  ASSERT_TRUE(s.valid);
  // (age of the pose, whether it is usable)
  const std::vector<std::pair<crom::Duration, bool>> cases {
    {ns(0), true}, {ns(1), true}, {ns(49'999'999), true}, {ns(50'000'000), true},
    {ns(50'000'001), false}, {ns(1'000'000'000), false},
    {crom::Duration(std::chrono::hours(24 * 365)), false}, {ns(50'000'000), true},
    // A pose stamped after the cycle (a localizer that extrapolates) is usable.
    {ns(-1), true}, {ns(-1'000'000'000), true}, {ns(50'000'001), false}};
  crom::Time now = kStart;
  bool reported = false;
  for (std::size_t i = 0; i < cases.size(); ++i) {
    s.cycle_with_pose(now = now + ns(1'000'000), cases[i].first);
    reported = reported || !cases[i].second;
    const auto status = s.diagnostic("robot_pose");
    ASSERT_EQ(status.has_value(), reported) << "case " << i;
    if (status) {
      EXPECT_EQ(status->level == DiagnosticStatus::OK, cases[i].second) << "case " << i;
    }
  }
}

TEST_F(SafetyModuleTest, ARobotPoseThatIsNotFiniteIsNotUsableHoweverRecent)
{
  using Field = std::function<double & (Odometry &)>;
  const std::vector<Field> fields {
    [](Odometry & o) -> double & {return o.pose.pose.position.x;},
    [](Odometry & o) -> double & {return o.pose.pose.position.y;},
    [](Odometry & o) -> double & {return o.pose.pose.position.z;},
    [](Odometry & o) -> double & {return o.pose.pose.orientation.x;},
    [](Odometry & o) -> double & {return o.pose.pose.orientation.y;},
    [](Odometry & o) -> double & {return o.pose.pose.orientation.z;},
    [](Odometry & o) -> double & {return o.pose.pose.orientation.w;}};
  for (std::size_t i = 0; i < fields.size(); ++i) {
    for (const double value : {kNaN, kInf, -kInf}) {
      Supervised s(Parameters().set("safety.max_pose_age", 0.5));
      ASSERT_TRUE(s.valid);
      Odometry odom;
      odom.pose.pose.orientation.w = 1.0;
      s.pose(kStart, odom);
      s.cycle(kStart);
      ASSERT_FALSE(s.diagnostic("robot_pose")) << "a good pose first";

      fields[i](odom) = value;
      s.pose(kStart + ns(1), odom);
      s.cycle(kStart + ns(1));
      const auto status = s.diagnostic("robot_pose");
      ASSERT_TRUE(status) << "field " << i << " = " << value;
      EXPECT_EQ(status->level, DiagnosticStatus::ERROR) << "field " << i << " = " << value;
      EXPECT_EQ(status->message, "robot_pose is not finite");

      // A good one again: usable again.
      odom = Odometry();
      odom.pose.pose.orientation.w = 1.0;
      s.pose(kStart + ns(2), odom);
      s.cycle(kStart + ns(2));
      EXPECT_EQ(s.diagnostic("robot_pose")->level, DiagnosticStatus::OK);
    }
  }
  // What is not the pose itself (twist, covariance) is not looked at.
  Supervised s(Parameters().set("safety.max_pose_age", 0.5));
  Odometry odom;
  odom.twist.twist.linear.x = kNaN;
  odom.pose.covariance[0] = kInf;
  s.pose(kStart, odom);
  s.cycle(kStart);
  EXPECT_FALSE(s.diagnostic("robot_pose"));
}

TEST_F(SafetyModuleTest, OldThenFreshThenOldIsToldEachTime)
{
  Supervised s(Parameters().set("safety.max_pose_age", 0.2));
  ASSERT_TRUE(s.valid);
  easynav::testing::LogCapture log;
  crom::Time now = kStart;
  const auto level = [&] {return s.diagnostic("robot_pose")->level;};
  for (int round = 1; round <= 3; ++round) {
    // The localizer stops: its last pose grows old.
    s.pose(now);
    for (int i = 0; i < 30; ++i) {
      s.cycle(now = now + ns(10'000'000));
      if (round > 1 || i >= 20) {
        ASSERT_TRUE(s.diagnostic("robot_pose")) << round << ", " << i;
        EXPECT_EQ(level(), i >= 20 ? DiagnosticStatus::ERROR : DiagnosticStatus::OK) <<
          round << ", " << i;
      } else {
        EXPECT_FALSE(s.diagnostic("robot_pose")) << i;
      }
    }
    EXPECT_EQ(log.count({"robot_pose is 0.21 s old"}, "ERROR"), static_cast<std::size_t>(round));
    // And it is back.
    for (int i = 0; i < 10; ++i) {
      s.cycle_with_pose(now = now + ns(10'000'000), 0ms);
      EXPECT_EQ(level(), DiagnosticStatus::OK);
    }
    EXPECT_EQ(
      log.count({"robot_pose up to date"}, "INFO"), static_cast<std::size_t>(round));
  }
  EXPECT_FALSE(s.inhibited().has_value()) << "never, outside safety mode";
}

TEST_F(SafetyModuleTest, AnOldRobotPoseInhibitsMotionInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  Supervised s(safe().set("safety.max_pose_age", 0.5));
  ASSERT_TRUE(s.valid);

  // Said from the first cycle, also before there is a pose: nobody is left to guess.
  s.cycle(kStart);
  ASSERT_TRUE(s.inhibited().has_value());
  EXPECT_FALSE(*s.inhibited());

  s.cycle_with_pose(kStart + ns(1), 100ms);
  EXPECT_FALSE(*s.inhibited());

  s.cycle_with_pose(kStart + ns(2), 600ms);
  EXPECT_TRUE(*s.inhibited()) << "EasyNav keeps running, and the robot brakes";
  EXPECT_EQ(
    s.diagnostic("robot_pose")->message,
    "robot_pose is 0.6 s old (safety.max_pose_age: 0.5 s): motion inhibited");

  s.cycle_with_pose(kStart + ns(3), 0ms);
  EXPECT_FALSE(*s.inhibited());
  EXPECT_EQ(s.diagnostic("robot_pose")->level, DiagnosticStatus::OK);

  // Not finite is not usable either.
  Odometry nowhere;
  nowhere.pose.pose.position.y = kNaN;
  s.pose(kStart + ns(4), nowhere);
  s.cycle(kStart + ns(4));
  EXPECT_TRUE(*s.inhibited());
  EXPECT_EQ(s.diagnostic("robot_pose")->message, "robot_pose is not finite: motion inhibited");
  s.cycle_with_pose(kStart + ns(5), 0ms);
  EXPECT_FALSE(*s.inhibited());
}

TEST_F(SafetyModuleTest, MotionIsInhibitedForAsLongAsThePoseIsOldAndWrittenOnlyWhenItChanges)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  Supervised s(safe().set("safety.max_pose_age", 0.2));
  ASSERT_TRUE(s.valid);
  const auto changes = [&] {
      s.reader.begin_cycle();
      return s.reader.changes(easynav::kInhibitMotionKey);
    };
  crom::Time now = kStart;
  s.pose(now);
  std::uint64_t expected = 0;
  for (int round = 0; round < 3; ++round) {
    for (int i = 1; i <= 40; ++i) {
      s.cycle(now = now + ns(10'000'000));
      EXPECT_EQ(*s.inhibited(), i > 20) << round << ", " << i;
    }
    s.pose(now);
    s.cycle(now);
    EXPECT_FALSE(*s.inhibited());
    // false (first round only), true, false.
    expected += round == 0 ? 3 : 2;
    EXPECT_EQ(changes(), expected) << round;
  }
}

TEST_F(SafetyModuleTest, MotionIsNotLeftInhibitedWhenThePoseIsNotCheckedAnyMore)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  Supervised s(safe().set("safety.max_pose_age", 0.5));
  ASSERT_TRUE(s.valid);
  s.cycle_with_pose(kStart, 10s);
  ASSERT_TRUE(*s.inhibited());

  // (In safety mode the configuration is frozen: as if EasyNav started again.)
  s.node.unfreeze_parameters();
  // Configured again with the check off: what it inhibited is released.
  s.node.param("safety.max_pose_age", 1.0).set(0.0);
  ASSERT_TRUE(s.supervisor.check_system(s.node));
  s.supervisor.on_activate();
  s.cycle(kStart + ns(1));
  EXPECT_FALSE(*s.inhibited());

  // On again, old again; then out of safety mode: released too, and only an ERROR.
  s.node.param("safety.max_pose_age", 1.0).set(0.5);
  ASSERT_TRUE(s.supervisor.check_system(s.node));
  s.supervisor.on_activate();
  s.cycle(kStart + ns(2));
  ASSERT_TRUE(*s.inhibited());
  s.node.param("safety.mode", true).set(false);
  ASSERT_TRUE(s.supervisor.check_system(s.node));
  s.supervisor.on_activate();
  s.cycle(kStart + ns(3));
  EXPECT_FALSE(*s.inhibited());
  EXPECT_EQ(s.diagnostic("robot_pose")->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    s.diagnostic("robot_pose")->message, "robot_pose is 10 s old (safety.max_pose_age: 0.5 s)");
}
