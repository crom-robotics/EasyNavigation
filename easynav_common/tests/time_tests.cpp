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

#include <cstdint>

#include "gtest/gtest.h"

#include "easynav_common/Time.hpp"

namespace
{
crom::Time at(std::int64_t ns) {return crom::Time::from_nanoseconds(ns);}
}  // namespace

TEST(TimeTest, StampsAndInstants)
{
  crom::builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 345'000'000;
  EXPECT_EQ(easynav::to_time(stamp), at(12'345'000'000));
  EXPECT_EQ(easynav::to_stamp(at(12'345'000'000)), stamp);
  EXPECT_EQ(easynav::to_time(crom::builtin_interfaces::msg::Time()), crom::Time());
  EXPECT_EQ(easynav::to_stamp(crom::Time()), crom::builtin_interfaces::msg::Time());
}

TEST(TimeTest, RoundTripAtTheEdges)
{
  for (const std::int64_t ns : {std::int64_t{1}, std::int64_t{999'999'999},
      std::int64_t{1'000'000'000}, std::int64_t{1'765'180'800'123'456'789},
      std::int64_t{2'147'483'647} *1'000'000'000 + 999'999'999})
  {
    EXPECT_EQ(easynav::to_time(easynav::to_stamp(at(ns))), at(ns)) << ns;
    EXPECT_LT(easynav::to_stamp(at(ns)).nanosec, 1'000'000'000u) << ns;
  }
  // Beyond 32 bits of seconds: the nearest stamp that fits, never a wrapped one.
  const auto latest = easynav::to_stamp(at(INT64_MAX));
  EXPECT_EQ(latest.sec, INT32_MAX);
  EXPECT_EQ(latest.nanosec, 999'999'999u);
}

TEST(TimeTest, BeforeTheEpochTheNanosecondsStayPositive)
{
  const auto stamp = easynav::to_stamp(at(-1));
  EXPECT_EQ(stamp.sec, -1);
  EXPECT_EQ(stamp.nanosec, 999'999'999u);
  EXPECT_EQ(easynav::to_time(stamp), at(-1));
  const auto whole = easynav::to_stamp(at(-2'000'000'000));
  EXPECT_EQ(whole.sec, -2);
  EXPECT_EQ(whole.nanosec, 0u);
}
