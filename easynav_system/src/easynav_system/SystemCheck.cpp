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
/// \brief Implementation of the check of the system.

#include "easynav_system/SystemCheck.hpp"

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

extern char ** environ;

namespace easynav
{

namespace
{

constexpr char kDescribe[] = "CROM_DESCRIBE";
constexpr std::size_t kLongestTail = 2000;

std::string contents(const std::filesystem::path & path)
{
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), {}};
}

// The end of what a program wrote: where it says why it failed.
std::string tail(const std::filesystem::path & path)
{
  const auto text = contents(path);
  return text.size() > kLongestTail ? "..." + text.substr(text.size() - kLongestTail) : text;
}

// A directory of its own, gone with it.
struct Scratch
{
  Scratch()
  {
    std::error_code none;
    const auto base = std::filesystem::temp_directory_path(none);
    std::string name = ((none ? "/tmp" : base) / "easynav-check-XXXXXX").string();
    if (mkdtemp(name.data()) != nullptr) {path = name;}
  }
  ~Scratch()
  {
    std::error_code none;
    if (!path.empty()) {std::filesystem::remove_all(path, none);}
  }
  Scratch(const Scratch &) = delete;
  Scratch & operator=(const Scratch &) = delete;
  std::filesystem::path path;
};

std::vector<char *> pointers(std::vector<std::string> & texts)
{
  std::vector<char *> all;
  for (auto & text : texts) {
    all.push_back(text.data());
  }
  all.push_back(nullptr);
  return all;
}

std::vector<std::string> own_command()
{
  const auto line = contents("/proc/self/cmdline");
  std::vector<std::string> words;
  for (std::size_t from = 0; from < line.size(); ) {
    const auto end = line.find('\0', from);
    words.push_back(line.substr(from, end - from));
    from = end == std::string::npos ? line.size() : end + 1;
  }
  return words;
}

// This environment, with these variables instead of its own.
std::vector<std::string> environment(const std::vector<std::string> & with)
{
  std::vector<std::string> all = with;
  for (char ** entry = environ; *entry != nullptr; ++entry) {
    const std::string variable = *entry;
    const auto name = variable.substr(0, variable.find('=') + 1);
    bool replaced = false;
    for (const auto & other : with) {
      replaced = replaced || other.compare(0, name.size(), name) == 0;
    }
    if (!replaced) {all.push_back(variable);}
  }
  return all;
}

// Runs a program in a group of its own and waits for it; empty if it ended with 0. What it
// writes goes to `output`. It never outlives this call.
std::string run(
  const std::string & program, std::vector<std::string> command,
  std::vector<std::string> variables, const std::filesystem::path & output,
  std::chrono::milliseconds timeout)
{
  posix_spawn_file_actions_t files;
  posix_spawnattr_t attributes;
  posix_spawn_file_actions_init(&files);
  posix_spawnattr_init(&attributes);
  posix_spawn_file_actions_addopen(&files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_addopen(
    &files, STDOUT_FILENO, output.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
  posix_spawn_file_actions_adddup2(&files, STDOUT_FILENO, STDERR_FILENO);
  // Its signals as a program expects them, whatever this process does with its own.
  sigset_t none, defaults;
  sigemptyset(&none);
  sigemptyset(&defaults);
  for (const int signal : {SIGINT, SIGTERM, SIGPIPE}) {
    sigaddset(&defaults, signal);
  }
  posix_spawnattr_setsigmask(&attributes, &none);
  posix_spawnattr_setsigdefault(&attributes, &defaults);
  posix_spawnattr_setpgroup(&attributes, 0);
  posix_spawnattr_setflags(
    &attributes, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
  pid_t child = -1;
  const int failed = posix_spawnp(
    &child, program.c_str(), &files, &attributes, pointers(command).data(),
    pointers(variables).data());
  posix_spawn_file_actions_destroy(&files);
  posix_spawnattr_destroy(&attributes);
  if (failed != 0) {
    return std::string("it cannot be run: ") + std::strerror(failed);
  }

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (true) {
    int status = 0;
    siginfo_t ended {};
    if (waitid(P_PID, child, &ended, WEXITED | WNOHANG | WNOWAIT) != 0 && errno != EINTR) {
      return std::string("it was lost: ") + std::strerror(errno);
    }
    if (ended.si_pid == child) {
      // Whatever it left behind, while its number is still its own.
      kill(-child, SIGKILL);
      waitpid(child, &status, 0);
      if (WIFEXITED(status) && WEXITSTATUS(status) == 0) {return "";}
      return WIFEXITED(status) ? "it ended with " + std::to_string(WEXITSTATUS(status)) :
             "signal " + std::to_string(WTERMSIG(status)) + " ended it";
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      kill(-child, SIGKILL);
      waitpid(child, &status, 0);
      return "no answer in " + std::to_string(timeout.count()) + " ms";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

}  // namespace

bool is_describing_itself()
{
  const char * asked = std::getenv(kDescribe);
  const std::string value = asked != nullptr ? asked : "";
  return !value.empty() && value != "0";
}

SystemCheckResult check_this_process(
  const std::string & file, const std::string & process, const SystemCheckPrograms & programs)
{
  std::error_code none;
  if (!std::filesystem::is_regular_file(file, none)) {
    return {false, "there is no system file " + file};
  }
  const Scratch scratch;
  if (scratch.path.empty()) {
    return {false, "there is no room for temporary files"};
  }
  const auto said = scratch.path / "said.yaml";
  const auto output = scratch.path / "output";

  // As crom check asks the other processes: with no way to reach the network of the robot.
  auto itself = programs.itself.empty() ? own_command() : programs.itself;
  if (itself.empty()) {
    return {false, "the arguments of this process are not known"};
  }
  const std::string program = programs.itself.empty() ? "/proc/self/exe" : itself.front();
  auto why = run(
    program, itself,
    environment(
      {std::string(kDescribe) + "=" + said.string(), "ROS_AUTOMATIC_DISCOVERY_RANGE=OFF",
        "ZENOH_CONFIG_OVERRIDE=connect/endpoints=[];listen/endpoints=[];"
        "scouting/multicast/enabled=false"}),
    output, programs.timeout);
  if (why.empty() && !std::filesystem::exists(said, none)) {
    why = "it did not say what it declares";
  }
  if (!why.empty()) {
    return {false, "EasyNav could not describe itself: " + why + "\n" + tail(output)};
  }

  why = run(
    programs.crom,
    {programs.crom, "check", "--file", file, process + "=" + said.string()}, environment({}),
    output, programs.timeout);
  return {why.empty(), why.empty() ? contents(output) : "crom check: " + why + "\n" + tail(output)};
}

}  // namespace easynav
