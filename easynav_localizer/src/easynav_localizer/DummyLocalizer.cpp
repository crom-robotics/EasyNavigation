// Copyright 2025 Intelligent Robotics Lab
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
/// \brief Implementation of the DummyLocalizer class.

#include <chrono>

#include "easynav_common/TFInfo.hpp"
#include "easynav_localizer/DummyLocalizer.hpp"

namespace easynav
{

void DummyLocalizer::on_initialize()
{
  cycle_time_rt_ = parameter("cycle_time_rt", 0.0);
  cycle_time_nort_ = parameter("cycle_time_nort", 0.0);

  // Fixed: the real-time readers of /tf read them wait-free.
  tf_rt_.emplace(map_to_odom_broadcaster());
  tf_.emplace(map_to_odom_broadcaster());
}

void DummyLocalizer::tell(crom::TfBroadcaster & tf, crom::Time now)
{
  const auto & tf_info = get_tf_info();
  tf.send(tf_info.map_frame, tf_info.odom_frame, now, crom::Transform());
}

void DummyLocalizer::update_rt([[maybe_unused]] NavState & nav_state)
{
  namespace chr = std::chrono;
  auto start = chr::steady_clock::now();

  tell(*tf_rt_, cycle().now());

  // Busy wait to simulate processing time
  while (chr::duration<double>(chr::steady_clock::now() - start).count() < cycle_time_rt_) {}
}

void DummyLocalizer::update([[maybe_unused]] NavState & nav_state)
{
  namespace chr = std::chrono;
  auto start = chr::steady_clock::now();

  tell(*tf_, cycle().now());

  // Busy wait to simulate processing time
  while (chr::duration<double>(chr::steady_clock::now() - start).count() < cycle_time_nort_) {}
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::DummyLocalizer, easynav::LocalizerMethodBase)
