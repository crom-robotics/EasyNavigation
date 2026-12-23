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
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "crom/rcl_interfaces/msg/parameter_type.hpp"
#include "crom/rcl_interfaces/srv/get_parameters.hpp"
#include "crom/rcl_interfaces/srv/list_parameters.hpp"

#include "easynav_system/safety/ConfigurationFingerprint.hpp"

namespace easynav::safety
{

namespace
{

using crom::rcl_interfaces::msg::ParameterType;
using crom::rcl_interfaces::msg::ParameterValue;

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

const char * type_name(std::uint8_t type)
{
  switch (type) {
    case ParameterType::PARAMETER_BOOL: return "bool";
    case ParameterType::PARAMETER_INTEGER: return "integer";
    case ParameterType::PARAMETER_DOUBLE: return "double";
    case ParameterType::PARAMETER_STRING: return "string";
    case ParameterType::PARAMETER_BYTE_ARRAY: return "byte_array";
    case ParameterType::PARAMETER_BOOL_ARRAY: return "bool_array";
    case ParameterType::PARAMETER_INTEGER_ARRAY: return "integer_array";
    case ParameterType::PARAMETER_DOUBLE_ARRAY: return "double_array";
    case ParameterType::PARAMETER_STRING_ARRAY: return "string_array";
    default: return "not_set";
  }
}

std::string value_of(const ParameterValue & value)
{
  const auto boolean = [](bool b) {return std::string(b ? "true" : "false");};
  const auto integer = [](auto i) {return std::to_string(static_cast<int64_t>(i));};
  switch (value.type) {
    case ParameterType::PARAMETER_BOOL: return boolean(value.bool_value);
    case ParameterType::PARAMETER_INTEGER: return integer(value.integer_value);
    case ParameterType::PARAMETER_DOUBLE: return exact(value.double_value);
    case ParameterType::PARAMETER_STRING: return quote(value.string_value);
    case ParameterType::PARAMETER_BYTE_ARRAY: return list(value.byte_array_value, integer);
    case ParameterType::PARAMETER_BOOL_ARRAY: return list(value.bool_array_value, boolean);
    case ParameterType::PARAMETER_INTEGER_ARRAY:
      return list(value.integer_array_value, integer);
    case ParameterType::PARAMETER_DOUBLE_ARRAY: return list(value.double_array_value, exact);
    case ParameterType::PARAMETER_STRING_ARRAY: return list(value.string_array_value, quote);
    default: return "";
  }
}

// Asks \p node one of its own parameter services, and has it answer at once: nobody waits
// for a cycle (there may be none running).
template<typename Service>
typename Service::Response ask_itself(
  crom::Component & node, const std::string & service, const typename Service::Request & request)
{
  const std::string ns = node.node_namespace();
  const std::string name = (ns == "/" ? "" : ns) + "/" + node.name() + "/" + service;
  auto client = node.client<Service>(name);
  const std::uint64_t asked = client.call(request);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  do {
    node.serve_parameters();
    while (auto answer = client.take()) {
      if (answer->first == asked) {
        return std::move(answer->second);
      }
    }
    client.wait(std::chrono::milliseconds(2));
  } while (std::chrono::steady_clock::now() < deadline);
  throw std::runtime_error("no answer from " + name);
}

}  // namespace

Parameters
parameters_of(crom::Component & node)
{
  using crom::rcl_interfaces::srv::GetParameters;
  using crom::rcl_interfaces::srv::ListParameters;

  // No prefixes, depth 0: every parameter, at any depth.
  const auto listed = ask_itself<ListParameters>(node, "list_parameters", {});
  GetParameters::Request request;
  request.names = listed.result.names;
  const auto got = ask_itself<GetParameters>(node, "get_parameters", request);
  if (got.values.size() != request.names.size()) {
    throw std::runtime_error("incomplete parameters from " + node.name());
  }
  Parameters parameters;
  for (size_t i = 0; i < request.names.size(); ++i) {
    parameters.emplace(request.names[i], got.values[i]);
  }
  return parameters;
}

std::string
configuration_dump(const Nodes & nodes)
{
  // Names cannot hold spaces, parentheses, '=' or newlines, and values are typed, exact and
  // quoted: two different configurations never give the same text.
  std::ostringstream dump;
  for (const auto & [name, node] : nodes) {
    for (const auto & [parameter_name, value] : parameters_of(*node)) {
      dump << name << "/" << parameter_name << " (" << type_name(value.type) << ") = " <<
        value_of(value) << "\n";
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
    const auto parameters = parameters_of(*node);
    for (const auto & [types, value] : parameters) {
      if (types.size() < 6 || types.compare(types.size() - 6, 6, "_types") != 0 ||
        value.type != ParameterType::PARAMETER_STRING_ARRAY)
      {
        continue;
      }
      for (const auto & alias : value.string_array_value) {
        const auto plugin = parameters.find(alias + ".plugin");
        plugins << "\n  " << name << ": " << alias << " [" <<
          (plugin != parameters.end() ? plugin->second.string_value : "") << "]";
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
