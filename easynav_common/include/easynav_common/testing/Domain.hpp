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

#ifndef EASYNAV_COMMON__TESTING__DOMAIN_HPP_
#define EASYNAV_COMMON__TESTING__DOMAIN_HPP_

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "crom/crom.hpp"

#include "easynav_common/Cycles.hpp"

namespace easynav
{
namespace testing
{

/// @brief A CROM domain of its own for a test: nothing of it is seen outside, and nothing
/// is left when it ends. Components made while it lives are in it.
class Domain
{
public:
  Domain()
  {
    static std::atomic<int> next {0};
    dir_ = "/dev/shm/easynav-test-" + std::to_string(getpid()) + "-" + std::to_string(next++);
    remove_all(dir_);
    setenv("CROM_SHM_DIR", dir_.c_str(), 1);
    setenv("ROS_DOMAIN_ID", "77", 1);
    // No gateway: a test talks to nobody outside
    setenv("CROM_AUTOSTART", "0", 1);
  }

  ~Domain()
  {
    unsetenv("CROM_SHM_DIR");
    unsetenv("ROS_DOMAIN_ID");
    unsetenv("CROM_AUTOSTART");
    remove_all(dir_);
  }

  Domain(const Domain &) = delete;
  Domain & operator=(const Domain &) = delete;

  const std::string & dir() const {return dir_;}

private:
  // Never throws: a file that CROM removes meanwhile (a writer gone, swept) is no failure, and
  // the directory is removed again until nothing is left.
  static void remove_all(const std::string & dir)
  {
    std::error_code error;
    for (int i = 0; i < 100 && std::filesystem::exists(dir, error); ++i) {
      std::filesystem::remove_all(dir, error);
    }
  }

  std::string dir_;
};

/// @brief Runs `step(crom::Cycle &)` in `cycles` cycles of a component, one every
/// millisecond: what a test uses to call code that works inside a cycle.
template<typename Step>
crom::RunReport in_cycles(crom::Component & component, Step && step, std::uint64_t cycles = 1)
{
  auto schedule = crom::Schedule::every(std::chrono::milliseconds(1));
  schedule.max_cycles(cycles).handle_signals(false);
  return component.run(schedule, crom::Inputs(), step);
}

/// @brief Like in_cycles(), in an activity of a component called kRealTimeCycle: what keeps
/// the transforms of `component.tf(kRealTimeCycle)`. It is made active first if it is not.
template<typename Step>
crom::RunReport in_rt_cycles(crom::Component & component, Step && step, std::uint64_t cycles = 1)
{
  if (component.state() != crom::State::Active) {
    in_cycles(component, [](crom::Cycle &) {});
  }
  auto schedule = crom::Schedule::every(std::chrono::milliseconds(1));
  schedule.max_cycles(cycles).handle_signals(false);
  component.activity(kRealTimeCycle, schedule, std::forward<Step>(step));
  return crom::run(component).activities.at(0);
}

/// @brief The value of a parameter as a command line gives it.
inline std::string parameter_text(bool value) {return value ? "true" : "false";}
inline std::string parameter_text(const std::string & value) {return "\"" + value + "\"";}
inline std::string parameter_text(const char * value) {return parameter_text(std::string(value));}
inline std::string parameter_text(double value)
{
  // As YAML writes them: "inf" alone would be read as text
  if (std::isnan(value)) {return ".nan";}
  if (std::isinf(value)) {return value > 0 ? ".inf" : "-.inf";}
  std::ostringstream out;
  out.precision(17);
  out << value;
  // A double stays one: "1" would be read as a whole number
  return out.str().find_first_of(".en") == std::string::npos ? out.str() + ".0" : out.str();
}
inline std::string parameter_text(int value) {return std::to_string(value);}
inline std::string parameter_text(long value) {return std::to_string(value);}  // NOLINT
template<typename T>
std::string parameter_text(const std::vector<T> & values)
{
  std::string out = "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    out += (i > 0 ? ", " : "") + parameter_text(static_cast<T>(values[i]));
  }
  return out + "]";
}

/// @brief The parameters a component of a test is made with.
///
///     crom::Component node("planner_node", "/", Parameters().set("simple.freq", 3.0).arguments());
class Parameters
{
public:
  template<typename T>
  Parameters & set(const std::string & name, const T & value)
  {
    arguments_.push_back("-p");
    arguments_.push_back(name + ":=" + parameter_text(value));
    return *this;
  }

  /// @brief A command line that gives them: what crom::Component takes.
  const std::vector<std::string> & arguments() const {return arguments_;}

private:
  std::vector<std::string> arguments_ {"test", "--ros-args"};
};

}  // namespace testing
}  // namespace easynav

#endif  // EASYNAV_COMMON__TESTING__DOMAIN_HPP_
