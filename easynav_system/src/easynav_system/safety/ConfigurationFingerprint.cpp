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
/// \brief Implementation of the configuration fingerprint.

#include <openssl/evp.h>

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <variant>
#include <vector>

#include "easynav_system/safety/ConfigurationFingerprint.hpp"

namespace easynav::safety
{

namespace
{

std::string quote(const std::string & text)
{
  std::ostringstream out;
  out << '"';
  for (const unsigned char c : text) {
    switch (c) {
      case '"': out << "\\\""; break;
      case '\\': out << "\\\\"; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default:
        if (c < 0x20 || c == 0x7f) {
          out << "\\x" << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(c) <<
            std::dec;
        } else {
          out << c;
        }
    }
  }
  out << '"';
  return out.str();
}

// The shortest text that reads back as the same double: distinct doubles never print the same.
std::string exact(double value)
{
  char buffer[32];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  return std::string(buffer, result.ptr);
}

template<typename T, typename F>
std::string list(const std::vector<T> & values, F format)
{
  std::string out = "[";
  for (size_t i = 0; i < values.size(); ++i) {
    out += (i > 0 ? ", " : "") + format(values[i]);
  }
  return out + "]";
}

// The names of the types, in the order of crom::ParamValue.
const char * type_name(const crom::ParamValue & value)
{
  static const char * const names[] = {"bool", "integer", "double", "string", "byte_array",
    "bool_array", "integer_array", "double_array", "string_array"};
  return names[value.index()];
}

struct ValueText
{
  static std::string boolean(bool b) {return b ? "true" : "false";}
  static std::string integer(std::int64_t i) {return std::to_string(i);}

  std::string operator()(bool v) const {return boolean(v);}
  std::string operator()(std::int64_t v) const {return integer(v);}
  std::string operator()(double v) const {return exact(v);}
  std::string operator()(const std::string & v) const {return quote(v);}
  std::string operator()(const std::vector<std::uint8_t> & v) const {return list(v, integer);}
  std::string operator()(const std::vector<bool> & v) const {return list(v, boolean);}
  std::string operator()(const std::vector<std::int64_t> & v) const {return list(v, integer);}
  std::string operator()(const std::vector<double> & v) const {return list(v, exact);}
  std::string operator()(const std::vector<std::string> & v) const {return list(v, quote);}
};

}  // namespace

std::string
configuration_dump(const Nodes & nodes)
{
  // Names cannot hold spaces, parentheses, '=' or newlines, and values are typed, exact and
  // quoted: two different configurations never give the same text.
  std::ostringstream dump;
  for (const auto & [name, node] : nodes) {
    for (const auto & [parameter_name, value] : node->param_values()) {
      dump << name << "/" << parameter_name << " (" << type_name(value) << ") = " <<
        std::visit(ValueText(), value) << "\n";
    }
  }
  return dump.str();
}

std::string
sha256_hex(const std::string & data)
{
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  if (EVP_Digest(data.data(), data.size(), digest, &length, EVP_sha256(), nullptr) != 1) {
    return "";
  }
  std::ostringstream hex;
  for (unsigned int i = 0; i < length; ++i) {
    hex << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(digest[i]);
  }
  return hex.str();
}

std::string
loaded_plugins(const Nodes & nodes)
{
  std::ostringstream plugins;
  for (const auto & [name, node] : nodes) {
    const auto parameters = node->param_values();
    for (const auto & [types, value] : parameters) {
      const auto * aliases = std::get_if<std::vector<std::string>>(&value);
      if (types.size() < 6 || types.compare(types.size() - 6, 6, "_types") != 0 || !aliases) {
        continue;
      }
      for (const auto & alias : *aliases) {
        const auto plugin = parameters.find(alias + ".plugin");
        const auto * type =
          plugin != parameters.end() ? std::get_if<std::string>(&plugin->second) : nullptr;
        plugins << "\n  " << name << ": " << alias << " [" << (type ? *type : "") << "]";
      }
    }
  }
  return plugins.str();
}

std::string
log_directory()
{
  namespace fs = std::filesystem;
  const auto env = [](const char * name) {
      const char * value = std::getenv(name);
      return std::string(value != nullptr ? value : "");
    };
  if (const auto dir = env("ROS_LOG_DIR"); !dir.empty()) {
    return dir;
  }
  if (const auto home = env("ROS_HOME"); !home.empty()) {
    return (fs::path(home) / "log").string();
  }
  if (const auto home = env("HOME"); !home.empty()) {
    return (fs::path(home) / ".ros" / "log").string();
  }
  return "";
}

std::string
dump_file_name(const std::string & ns, const std::string & hash)
{
  std::string prefix = ns;
  prefix.erase(0, prefix.find_first_not_of('/'));
  std::replace(prefix.begin(), prefix.end(), '/', '_');
  return "easynav_configuration_" + (prefix.empty() ? "" : prefix + "_") + hash + ".txt";
}

std::string
save_dump(const std::string & dump, const std::string & path)
{
  namespace fs = std::filesystem;
  std::error_code error;
  if (fs::exists(path, error)) {
    return "";  // Same hash: same contents.
  }
  fs::create_directories(fs::path(path).parent_path(), error);
  if (error) {
    return error.message();
  }

  // Written aside and renamed: never a half-written file under the final name.
  const auto tmp = path + ".tmp";
  {
    std::ofstream file(tmp);
    file << dump;
    if (!file) {
      return "unable to write " + tmp;
    }
  }
  fs::rename(tmp, path, error);
  if (error) {
    fs::remove(tmp, error);
    return "unable to write " + path;
  }
  return "";
}

}  // namespace easynav::safety
