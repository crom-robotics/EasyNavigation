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

#ifndef EASYNAV_COMMON__TESTING__LOGCAPTURE_HPP_
#define EASYNAV_COMMON__TESTING__LOGCAPTURE_HPP_

#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace easynav
{
namespace testing
{

/// @brief Records what the components say while it lives: the lines CROM prints on the
/// standard error ("[WARN] [stamp] [name]: text"). One at a time.
class LogCapture
{
public:
  LogCapture()
  {
    std::fflush(stderr);
    char path[] = "/tmp/easynav-log-XXXXXX";
    const int file = mkstemp(path);
    path_ = path;
    saved_ = dup(STDERR_FILENO);
    dup2(file, STDERR_FILENO);
    close(file);
  }

  ~LogCapture()
  {
    std::fflush(stderr);
    dup2(saved_, STDERR_FILENO);
    close(saved_);
    // What was said is still for whoever reads the output of the test
    for (const auto & line : lines()) {
      std::fprintf(stderr, "%s\n", line.c_str());
    }
    unlink(path_.c_str());
  }

  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;

  /// @brief The messages of level `level` ("WARN" by default; empty: any) that contain
  /// every one of `parts`.
  std::vector<std::string> find(
    const std::vector<std::string> & parts, const std::string & level = "WARN") const
  {
    std::vector<std::string> found;
    for (const auto & line : lines()) {
      if (!level.empty() && line.rfind("[" + level + "]", 0) != 0) {
        continue;
      }
      bool all = true;
      for (const auto & part : parts) {
        all = all && line.find(part) != std::string::npos;
      }
      if (all) {
        found.push_back(line);
      }
    }
    return found;
  }

  /// @brief How many messages contain every one of `parts` (warnings by default).
  size_t count(const std::vector<std::string> & parts, const std::string & level = "WARN") const
  {
    return find(parts, level).size();
  }

private:
  std::vector<std::string> lines() const
  {
    std::fflush(stderr);
    std::vector<std::string> lines;
    std::ifstream file(path_);
    for (std::string line; std::getline(file, line); ) {
      lines.push_back(line);
    }
    return lines;
  }

  std::string path_;
  int saved_ {-1};
};

}  // namespace testing
}  // namespace easynav

#endif  // EASYNAV_COMMON__TESTING__LOGCAPTURE_HPP_
