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
/// \brief The helpers of the tests give components the values they are asked to.

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"

#include "easynav_common/testing/Domain.hpp"

using easynav::testing::Parameters;
using easynav::testing::parameter_text;

TEST(TestingParameters, DoublesAreWrittenAsDoubles)
{
  EXPECT_EQ(parameter_text(1.0), "1.0");
  EXPECT_EQ(parameter_text(-2.5), "-2.5");
  EXPECT_EQ(parameter_text(1e300), "1.0000000000000001e+300");
  EXPECT_EQ(parameter_text(std::numeric_limits<double>::infinity()), ".inf");
  EXPECT_EQ(parameter_text(-std::numeric_limits<double>::infinity()), "-.inf");
  EXPECT_EQ(parameter_text(std::nan("")), ".nan");
}

TEST(TestingParameters, AComponentGetsEachValueAsItWasSet)
{
  easynav::testing::Domain domain;
  const double inf = std::numeric_limits<double>::infinity();
  crom::Component node(
    "node", "/", Parameters().set("a", 0.5).set("whole", 3.0).set("big", 1e300)
    .set("up", inf).set("down", -inf).set("nan", std::nan("")).set("n", 7)
    .set("flag", true).set("text", "inf").set("list", std::vector<double>{1.0, -inf})
    .arguments());
  EXPECT_DOUBLE_EQ(node.param("a", 0.0).get(), 0.5);
  EXPECT_DOUBLE_EQ(node.param("whole", 0.0).get(), 3.0);
  EXPECT_DOUBLE_EQ(node.param("big", 0.0).get(), 1e300);
  EXPECT_EQ(node.param("up", 0.0).get(), inf);
  EXPECT_EQ(node.param("down", 0.0).get(), -inf);
  // NaN is no value for a parameter: CROM refuses it
  EXPECT_THROW((void)node.param("nan", 0.0), crom::Error);
  EXPECT_EQ(node.param("n", std::int64_t {0}).get(), 7);
  EXPECT_TRUE(node.param("flag", false).get());
  EXPECT_EQ(node.param("text", std::string()).get(), "inf");
  EXPECT_EQ(node.param("list", std::vector<double>{}).get(), (std::vector<double>{1.0, -inf}));
}
