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

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <optional>
#include <regex>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/std_msgs/msg/string.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_system/RealTime.hpp"
#include "easynav_system/safety/ConfigurationFingerprint.hpp"
#include "easynav_system/safety/SafetySupervisor.hpp"

using easynav::safety::Nodes;
using easynav::testing::Parameters;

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
         .set("safety.status.timeout", 0.5);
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

TEST_F(SafetyModuleTest, ParametersOfANodeAreAllItDeclaredWithTheirValuesNow)
{
  auto n = node("n", Parameters().set("given", 7));
  n.param("given", 1);
  auto speed = n.param("speed", 0.5);
  n.param("deep.er.name", "x");

  auto parameters = easynav::safety::parameters_of(n);
  ASSERT_EQ(parameters.count("given"), 1u);
  EXPECT_EQ(parameters["given"].integer_value, 7) << "what was given, not the default";
  ASSERT_EQ(parameters.count("speed"), 1u);
  EXPECT_DOUBLE_EQ(parameters["speed"].double_value, 0.5);
  EXPECT_EQ(parameters.count("deep.er.name"), 1u) << "at any depth";
  EXPECT_EQ(parameters.count("never_declared"), 0u);

  // Changed, and declared later: what it has now.
  speed.set(0.75);
  n.param("late", true);
  parameters = easynav::safety::parameters_of(n);
  EXPECT_DOUBLE_EQ(parameters["speed"].double_value, 0.75);
  EXPECT_EQ(parameters.count("late"), 1u);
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

// (Official: HeartbeatAndRtMonitorParametersAreChecked. The real-time cycle is supervised by
// CROM in the port: there are no "safety.rt_monitor.*" parameters.)
TEST_F(SafetyModuleTest, HeartbeatParametersAreChecked)
{
  const std::vector<std::pair<double, bool>> cases {
    {-0.1, false}, {kNaN, false}, {kInf, false},
    {0.0, true},  // Off, outside the safety mode
    {0.1, true}};
  for (const auto & [period, expected] : cases) {
    EXPECT_EQ(valid(Parameters().set("safety.heartbeat.period", period)), expected) << period;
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
