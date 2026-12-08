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

#include "easynav_sensors/PointPerceptionsReader.hpp"

#include <chrono>
#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

#include "easynav_common/Time.hpp"

namespace easynav
{

PointPerceptionsReader::PointPerceptionsReader(
  crom::Component & component, const std::string & topic, std::chrono::nanoseconds max_age)
: in_(component.connect<sensor_msgs::msg::PointCloud2>(topic)), max_age_ns_(max_age.count())
{
  if (max_age_ns_ <= 0) {
    throw std::invalid_argument("the largest age of a perception must be positive");
  }
}

const PointPerceptions &
PointPerceptionsReader::read(std::int64_t now_ns)
{
  read();
  recent_.clear();
  for (const auto & perception : perceptions_) {
    if (now_ns - perception->stamp <= max_age_ns_) {recent_.push_back(perception);}
  }
  return recent_;
}

const PointPerceptions &
PointPerceptionsReader::read()
{
  bool changed = false;
  try {
    in_.drain(
      [&](const sensor_msgs::msg::PointCloud2 & msg, const crom::SampleInfo & info) {
        auto perception = std::make_shared<PointPerception>();
        try {
          convert(msg, perception->data);
        } catch (const std::exception &) {
        // Not a cloud: the last one of its sensor stays.
          return;
        }
        perception->frame_id = msg.header.frame_id;
        perception->stamp = to_ns(msg.header.stamp);
        perception->valid = true;
        perception->new_data = true;
        latest_[info.writer] = std::move(perception);
        changed = true;
    });
  } catch (const crom::Error &) {
    // What could not be taken now is taken in the next read; the perceptions stay.
  }
  if (changed) {
    perceptions_.clear();
    for (const auto & entry : latest_) {
      perceptions_.push_back(entry.second);
    }
  }
  return perceptions_;
}

}  // namespace easynav
