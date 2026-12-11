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

#ifndef EASYNAV_COMMON__TFINFO_HPP_
#define EASYNAV_COMMON__TFINFO_HPP_


#include "easynav_common/Singleton.hpp"
#include "easynav_common/types/TFInfo.hpp"

namespace easynav
{

/// @brief The names of the frames EasyNav works with, shared by every component.
///
/// The system writes them once it reads its configuration; everybody else reads them. The
/// transforms themselves are asked to the crom::Tf of each component.
class TFInfoRegistry : public Singleton<TFInfoRegistry>
{
public:
  TFInfoRegistry() = default;

  /// @brief The names. Set only in transitions, when no step of any loop runs (CROM
  /// D-87): read without a lock or a copy, also in real time.
  const TFInfo & get() const {return tf_info_;}

  /// @brief Sets the names; `tf_prefix`, if any, goes in front of every frame.
  void set(const TFInfo & tf_info)
  {
    tf_info_ = tf_info;
    if (!tf_info_.tf_prefix.empty()) {
      for (auto * frame : {&tf_info_.map_frame, &tf_info_.odom_frame, &tf_info_.robot_frame,
          &tf_info_.robot_footprint_frame, &tf_info_.world_frame})
      {
        *frame = tf_info_.tf_prefix + "/" + *frame;
      }
    }
  }

private:
  TFInfo tf_info_;

  SINGLETON_DEFINITIONS(TFInfoRegistry)
};

/// @brief The names of the frames EasyNav works with.
inline const TFInfo & get_tf_info() {return TFInfoRegistry::getInstance()->get();}

/// @brief Sets the names of the frames EasyNav works with.
inline void set_tf_info(const TFInfo & tf_info) {TFInfoRegistry::getInstance()->set(tf_info);}

}  // namespace easynav

#endif  // EASYNAV_COMMON__TFINFO_HPP_
