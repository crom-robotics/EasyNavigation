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
/// \brief A line of what EasyNav knows, for people: when its text is made and written.

#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"

#include "easynav_common/TextView.hpp"
#include "easynav_common/testing/Domain.hpp"

using easynav::TextView;
using easynav::testing::Parameters;
using String = crom::std_msgs::msg::String;

namespace
{

class TextViewTest : public ::testing::Test
{
protected:
  // A text that counts how often it is asked for.
  auto counted(const std::string & text)
  {
    return [this, text](bool) {
             ++asked_;
             return std::optional<std::string>(text);
           };
  }

  easynav::testing::Domain domain_;
  crom::Component node_ {"controller_node", "/robot1", Parameters().arguments()};
  crom::Component outside_ {"outside", "/", Parameters().arguments()};
  int asked_ {0};
};

}  // namespace

TEST_F(TextViewTest, ItIsOnTheStringviewOfItsTopicInTheNamespaceOfItsComponent)
{
  TextView view(node_, "controller_node/mpc/command");
  EXPECT_EQ(view.topic(), "controller_node/mpc/command");
  auto in = outside_.connect_in<String>("/robot1/controller_node/mpc/command/stringview");
  EXPECT_TRUE(view.show("1.0 m/s"));
  ASSERT_NE(in.get(), nullptr);
  EXPECT_EQ(in.get()->data, "1.0 m/s");
}

TEST_F(TextViewTest, AnAbsoluteTopicIsNotMoved)
{
  TextView view(node_, "/global/thing");
  auto in = outside_.connect_in<String>("/global/thing/stringview");
  EXPECT_TRUE(view.show("x"));
  ASSERT_NE(in.get(), nullptr);
}

TEST_F(TextViewTest, NobodyReadsNothingIsMadeNorWritten)
{
  TextView view(node_, "plan");
  EXPECT_FALSE(view.read());
  EXPECT_FALSE(view.show(counted("a path")));
  EXPECT_FALSE(view.show("a path"));
  EXPECT_EQ(asked_, 0);
  auto in = outside_.connect_in<String>("/robot1/plan/stringview");
  EXPECT_EQ(in.get(), nullptr);
  EXPECT_TRUE(view.read());
}

TEST_F(TextViewTest, AReaderThatComesGetsTheTextAndThenOnlyWhatChanges)
{
  TextView view(node_, "plan");
  auto in = outside_.connect_in<String>("/robot1/plan/stringview");
  EXPECT_TRUE(view.show(counted("3 poses")));
  ASSERT_NE(in.get(), nullptr);
  EXPECT_EQ(in.get()->data, "3 poses");
  // The same text: asked for, not written again.
  EXPECT_FALSE(view.show(counted("3 poses")));
  EXPECT_FALSE(in.updated());
  EXPECT_EQ(asked_, 2);
  // Another text: written.
  EXPECT_TRUE(view.show(counted("1 poses")));
  EXPECT_TRUE(in.updated());
  EXPECT_EQ(in.get()->data, "1 poses");
  // And back to an earlier one: it is a change too.
  EXPECT_TRUE(view.show(counted("3 poses")));
  EXPECT_EQ(in.get()->data, "3 poses");
}

TEST_F(TextViewTest, TheTextIsToldWhetherAReaderJustCame)
{
  TextView view(node_, "plan");
  std::vector<bool> again;
  const auto text = [&](bool newcomer) {
      again.push_back(newcomer);
      return std::optional<std::string>("x");
    };
  auto first = outside_.connect_in<String>("/robot1/plan/stringview");
  view.show(text);
  view.show(text);
  auto second = outside_.connect_in<String>("/robot1/plan/stringview");
  view.show(text);
  view.show(text);
  EXPECT_EQ(again, (std::vector<bool>{true, false, true, false}));
}

TEST_F(TextViewTest, NothingNewToSayWritesNothing)
{
  TextView view(node_, "plan");
  auto in = outside_.connect_in<String>("/robot1/plan/stringview");
  EXPECT_FALSE(view.show([](bool) {return std::optional<std::string>();}));
  EXPECT_EQ(in.get(), nullptr);
  EXPECT_TRUE(view.show("now"));
  EXPECT_FALSE(view.show([](bool) {return std::optional<std::string>();}));
  EXPECT_FALSE(in.updated() && in.get()->data != "now");
}

TEST_F(TextViewTest, ANewReaderGetsTheTextEvenIfItIsTheSame)
{
  TextView view(node_, "plan");
  {
    auto first = outside_.connect_in<String>("/robot1/plan/stringview");
    EXPECT_TRUE(view.show("same"));
  }
  // The first one left, and nobody reads.
  EXPECT_FALSE(view.show("same"));
  auto second = outside_.connect_in<String>("/robot1/plan/stringview");
  EXPECT_TRUE(view.show("same"));
  ASSERT_NE(second.get(), nullptr);
  EXPECT_EQ(second.get()->data, "same");
}

TEST_F(TextViewTest, LatchedWhoArrivesLaterFindsTheLastText)
{
  TextView view(node_, "plan");
  auto in = outside_.connect_in<String>("/robot1/plan/stringview");
  ASSERT_TRUE(view.show("kept"));
  crom::Options latched;
  latched.transient_local = true;
  auto late = outside_.connect_in<String>("/robot1/plan/stringview", latched);
  ASSERT_NE(late.get(), nullptr);
  EXPECT_EQ(late.get()->data, "kept");
}

TEST_F(TextViewTest, AnEmptyTextIsATextToo)
{
  TextView view(node_, "plan");
  auto in = outside_.connect_in<String>("/robot1/plan/stringview");
  EXPECT_TRUE(view.show(""));
  ASSERT_NE(in.get(), nullptr);
  EXPECT_EQ(in.get()->data, "");
  EXPECT_FALSE(view.show(""));
}

TEST_F(TextViewTest, ALongTextFits)
{
  TextView view(node_, "plan");
  auto in = outside_.connect_in<String>("/robot1/plan/stringview");
  const std::string text(200000, 'x');
  EXPECT_TRUE(view.show(text));
  ASSERT_NE(in.get(), nullptr);
  EXPECT_EQ(in.get()->data.size(), text.size());
}
