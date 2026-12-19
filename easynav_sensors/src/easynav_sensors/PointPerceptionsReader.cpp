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

#include "easynav_common/InternalTopics.hpp"
#include "easynav_common/Time.hpp"

namespace easynav
{

PointPerceptionsReader::PointPerceptionsReader(
  crom::Component & component, const std::string & topic, crom::Duration max_age)
: component_(component),
  in_(component.connect_in<crom::sensor_msgs::msg::PointCloud2>(topic, internal_input())),
  max_age_(max_age)
{
  if (max_age_ <= crom::Duration()) {
    throw std::invalid_argument("the largest age of a perception must be positive");
  }
}

const PointPerceptions &
PointPerceptionsReader::read(crom::Time now)
{
  read();
  recent_.clear();
  for (const auto & perception : perceptions_) {
    const crom::Duration age = now - perception->stamp;
    if (age <= max_age_ && age >= -max_age_) {
      recent_.push_back(perception);
    } else {
      tell_left_out(now, age);
    }
  }
  return recent_;
}

void
PointPerceptionsReader::tell_left_out(crom::Time now, crom::Duration age)
{
  // Once a second; and at once if time went back (a simulator that started again).
  if (told_at_ && now >= *told_at_ && now - *told_at_ < std::chrono::seconds(1)) {return;}
  told_at_ = now;
  // Hours away is no sensor late: the stamps and this time are of different clocks.
  constexpr crom::Duration kHour {std::chrono::hours(1)};
  const double age_s = age.seconds();
  const double max_age = max_age_.seconds();
  if (age > kHour || age < -kHour) {
    component_.warn(
      "Points on %s stamped %.1f s away from now (more than %.1f s): left out. The stamps and "
      "the time of the domain are of different clocks: is it the simulator's (crom clock, "
      "is /clock published?)", in_.topic().c_str(), age_s, max_age);
  } else {
    component_.warn(
      "Points on %s %.2f s %s (more than %.2f s): left out", in_.topic().c_str(),
      age_s > 0 ? age_s : -age_s, age_s > 0 ? "old" : "ahead of now", max_age);
  }
}

const PointPerceptions &
PointPerceptionsReader::read()
{
  bool changed = false;
  try {
    in_.drain(
      [&](const crom::sensor_msgs::msg::PointCloud2 & msg, const crom::SampleInfo & info) {
        auto perception = std::make_shared<PointPerception>();
        try {
          convert(msg, perception->data);
        } catch (const std::exception &) {
        // Not a cloud: the last one of its sensor stays.
          return;
        }
        perception->frame_id = msg.header.frame_id;
        perception->stamp = to_time(msg.header.stamp);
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
