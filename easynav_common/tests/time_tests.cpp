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

TEST(TimeTest, StampsAndInstants)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 345'000'000;
  EXPECT_EQ(easynav::to_ns(stamp), 12'345'000'000);
  EXPECT_EQ(easynav::to_stamp(12'345'000'000), stamp);
  EXPECT_EQ(easynav::to_ns(builtin_interfaces::msg::Time()), 0);
  EXPECT_EQ(easynav::to_stamp(0), builtin_interfaces::msg::Time());
}

TEST(TimeTest, RoundTripAtTheEdges)
{
  for (const std::int64_t ns : {std::int64_t{1}, std::int64_t{999'999'999},
      std::int64_t{1'000'000'000}, std::int64_t{1'765'180'800'123'456'789},
      std::int64_t{2'147'483'647} *1'000'000'000 + 999'999'999})
  {
    EXPECT_EQ(easynav::to_ns(easynav::to_stamp(ns)), ns) << ns;
    EXPECT_LT(easynav::to_stamp(ns).nanosec, 1'000'000'000u) << ns;
  }
}

TEST(TimeTest, BeforeTheEpochTheNanosecondsStayPositive)
{
  const auto stamp = easynav::to_stamp(-1);
  EXPECT_EQ(stamp.sec, -1);
  EXPECT_EQ(stamp.nanosec, 999'999'999u);
  EXPECT_EQ(easynav::to_ns(stamp), -1);
  const auto whole = easynav::to_stamp(-2'000'000'000);
  EXPECT_EQ(whole.sec, -2);
  EXPECT_EQ(whole.nanosec, 0u);
}

TEST(TimeTest, Seconds)
{
  EXPECT_DOUBLE_EQ(easynav::to_seconds(1'500'000'000), 1.5);
  EXPECT_DOUBLE_EQ(easynav::to_seconds(-250'000'000), -0.25);
  EXPECT_EQ(easynav::from_seconds(1.5), 1'500'000'000);
  EXPECT_EQ(easynav::from_seconds(0.1), 100'000'000) << "rounded, not truncated";
  EXPECT_EQ(easynav::from_seconds(-0.25), -250'000'000);
  EXPECT_EQ(easynav::from_seconds(0.0), 0);
}
