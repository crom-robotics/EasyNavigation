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
/// \brief What something says for people, as text on "<topic>/stringview".

#ifndef EASYNAV_COMMON__TEXTVIEW_HPP_
#define EASYNAV_COMMON__TEXTVIEW_HPP_

#include <optional>
#include <string>
#include <type_traits>
#include <utility>

#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

namespace easynav
{

/// @brief The suffix of the topics with the text of another one.
constexpr char kStringViewSuffix[] = "/stringview";

/**
 * @class TextView
 * @brief One line of what EasyNav knows, for people: text on "<topic>/stringview".
 *
 * What a printer of the NavState was. Whoever knows something (a node, a plugin) makes a
 * view of it and shows it from a cycle that is not real-time; the TUI and `ros2 easynav
 * nav_state` show every "stringview" there is, with no list of them anywhere.
 *
 * The text is only made when somebody reads the view, and only written when it differs from
 * the last one or a reader just came. Latched: who arrives later gets the last text.
 */
class TextView
{
public:
  /// @param component Whose namespace the topic is in.
  /// @param topic The topic the text is about (it need not exist): the view is on
  /// "<topic>/stringview".
  TextView(crom::Component & component, const std::string & topic)
  : topic_(topic), out_(component.connect_out<crom::std_msgs::msg::String>(
        topic + kStringViewSuffix, latched()))
  {}

  /// @brief The topic the text is about.
  [[nodiscard]] const std::string & topic() const {return topic_;}

  /// @brief Whether somebody reads the view now.
  [[nodiscard]] bool read() const {return out_.readers() > 0;}

  /**
   * @brief Shows what `text` gives, if somebody reads the view.
   * @param text Called with whether a reader just came: `std::optional<std::string>(bool
   * again)`. It gives the text now, or nothing when there is nothing new to say and `again`
   * is false. Not called when nobody reads.
   * @return Whether a text was written.
   */
  template<typename F, typename = std::enable_if_t<std::is_invocable_v<F, bool>>>
  bool show(F && text)
  {
    const std::size_t readers = out_.readers();
    const bool newcomer = readers > readers_;
    readers_ = readers;
    if (readers == 0) {
      return false;
    }
    std::optional<std::string> now = std::forward<F>(text)(newcomer);
    if (!now || (!newcomer && last_ && *now == *last_)) {
      return false;
    }
    crom::std_msgs::msg::String message;
    message.data = *now;
    out_.set(message);
    last_ = std::move(now);
    return true;
  }

  /// @brief Shows a text already made (cheap ones: a state, a name).
  bool show(const std::string & text)
  {
    return show([&text](bool) {return std::optional<std::string>(text);});
  }

private:
  static crom::Options latched()
  {
    crom::Options options;
    options.transient_local = true;
    return options;
  }

  std::string topic_;
  crom::Out<crom::std_msgs::msg::String> out_;
  std::size_t readers_ {0};
  std::optional<std::string> last_;
};

}  // namespace easynav

#endif  // EASYNAV_COMMON__TEXTVIEW_HPP_
