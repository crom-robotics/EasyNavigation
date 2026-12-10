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

#include <algorithm>
#include <cmath>
#include <exception>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/goals.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_system/SystemNode.hpp"

namespace easynav
{

using namespace std::chrono_literals;

SystemNode::SystemNode(const NodeArguments & arguments)
: crom::Component(make_component("system_node", arguments))
{
  controller_node_ = std::make_unique<ControllerNode>(arguments);
  localizer_node_ = std::make_unique<LocalizerNode>(arguments);
  maps_manager_node_ = std::make_unique<MapsManagerNode>(arguments);
  planner_node_ = std::make_unique<PlannerNode>(arguments);
  sensors_node_ = std::make_unique<SensorsNode>(arguments);
  recovery_node_ = std::make_unique<RecoveryManagerNode>(arguments);

  // EasyNav has one life cycle: this node's, which the others follow with their code for
  // it. Going up in this order, going down in reverse: the controller stops the robot first.
  const auto follow = [this](auto & node) {
      node.follow(*this, [&node](crom::Transition t) {return node.on_transition(t);});
    };
  follow(*sensors_node_);
  follow(*maps_manager_node_);
  follow(*localizer_node_);
  follow(*planner_node_);
  follow(*recovery_node_);
  follow(*controller_node_);

  // What the recovery system may ask of EasyNav is asked of this node, while it lives.
  actions_ = std::shared_ptr<SystemActions>(this, [](SystemActions *) {});
  recovery_node_->set_system_actions(actions_);
}

SystemNode::~SystemNode()
{
  actions_.reset();
  // The whole group, while its nodes still exist: the controller leaves the robot stopped.
  try {
    if (state() != crom::State::Finalized) {
      make_transition(*this, crom::Transition::Shutdown);
    }
  } catch (const std::exception & e) {
    error("EasyNav could not be shut down: %s", e.what());
  } catch (...) {
  }
}

bool
SystemNode::on_transition(crom::Transition transition)
{
  if (transition == crom::Transition::Configure) {
    return configure_or_undo([this] {return on_configure();}, [this] {views_.reset();});
  }
  if (transition == crom::Transition::Cleanup || transition == crom::Transition::Shutdown ||
    transition == crom::Transition::Error)
  {
    views_.reset();
  }
  // The other nodes do their part; the goal manager is kept (see on_configure()).
  return true;
}

bool
SystemNode::on_configure()
{
  if (!check_system_parameters()) {
    return false;
  }

  TFInfo tf_info;
  tf_info.tf_prefix = param("tf_prefix", tf_info.tf_prefix).get();
  tf_info.robot_frame = param("robot_frame", tf_info.robot_frame).get();
  tf_info.robot_footprint_frame =
    param("robot_footprint_frame", tf_info.robot_footprint_frame).get();
  tf_info.odom_frame = param("odom_frame", tf_info.odom_frame).get();
  tf_info.map_frame = param("map_frame", tf_info.map_frame).get();
  tf_info.world_frame = param("world_frame", tf_info.world_frame).get();
  set_tf_info(tf_info);
  tf_info = get_tf_info();

  info(
    "EasyNav configured with TFInfo: prefix='%s', map='%s', odom='%s', robot='%s', "
    "footprint='%s', world='%s'", tf_info.tf_prefix.c_str(), tf_info.map_frame.c_str(),
    tf_info.odom_frame.c_str(), tf_info.robot_frame.c_str(),
    tf_info.robot_footprint_frame.c_str(), tf_info.world_frame.c_str());

  // Before the other nodes: their code for configure reads it.
  configure_robot_geometry();

  if (stringview_freq_ > 0.0) {
    views_ = std::make_unique<StringViews>(
      *this, controller_node_->param("use_cmd_vel_stamped", false).get());
  }

  // Kept across cleanup and configure: a reconfiguration does not lose the mission.
  if (!goal_manager_) {
    goal_manager_ = std::make_unique<GoalManager>(*this);
  } else {
    goal_manager_->read_parameters();
  }
  return true;
}

void
SystemNode::configure_robot_geometry()
{
  const RobotGeometry defaults;
  RobotGeometry geometry;
  std::set<std::string> configured;
  for (const auto & [field, member] : std::vector<std::pair<std::string, double RobotGeometry::*>>{
      {"radius", &RobotGeometry::radius},
      {"inscribed_radius", &RobotGeometry::inscribed_radius},
      {"height", &RobotGeometry::height}})
  {
    const auto name = "robot_geometry." + field;
    geometry.*member = param(name, defaults.*member).get();
    // Explicitly configured: in the parameters, or changed while running.
    if (param_given(name) || geometry.*member != defaults.*member) {
      configured.insert(field);
    }
  }

  const std::vector<double> footprint =
    param("robot_geometry.footprint", std::vector<double>{}).get();
  for (size_t i = 0; i + 1 < footprint.size(); i += 2) {
    geometry.footprint.push_back({footprint[i], footprint[i + 1]});
  }
  if (!geometry.footprint.empty()) {
    configured.insert("footprint");
    // The radii follow from the footprint, unless given.
    if (configured.count("radius") == 0) {
      geometry.radius = footprint_radius(geometry.footprint);
    }
    if (configured.count("inscribed_radius") == 0) {
      geometry.inscribed_radius = footprint_inscribed_radius(geometry.footprint);
    }
  } else if (configured.count("inscribed_radius") == 0) {
    geometry.inscribed_radius = geometry.radius;  // A round robot, unless told otherwise
  }

  RobotGeometryRegistry::getInstance()->set_geometry(geometry, configured);
  info(
    "Robot geometry: radius=%.3f, inscribed_radius=%.3f, height=%.3f, %s", geometry.radius,
    geometry.inscribed_radius, geometry.height,
    geometry.footprint.empty() ? "round" :
    (std::to_string(geometry.footprint.size()) + "-vertex footprint").c_str());
}

bool
SystemNode::check_system_parameters()
{
  std::vector<std::string> errors;
  auto check = [&](const std::string & name, double value, bool valid,
    const std::string & expected) {
      if (!std::isfinite(value) || !valid) {
        errors.push_back(name + " = " + std::to_string(value) + " (" + expected + ")");
      }
    };

  rt_freq_ = param("rt_freq", 200.0).get();
  freq_ = param("freq", 200.0).get();
  check("rt_freq", rt_freq_, rt_freq_ > 0.0, "> 0");
  check("freq", freq_, freq_ > 0.0, "> 0");
  slow_freq_ = param("slow_freq", 10.0).get();
  check("slow_freq", slow_freq_, slow_freq_ > 0.0, "> 0");
  stringview_freq_ = param("stringview_freq", 5.0).get();
  check("stringview_freq", stringview_freq_, stringview_freq_ >= 0.0, ">= 0, 0: none");

  const RobotGeometry defaults;
  const double radius = param("robot_geometry.radius", defaults.radius).get();
  const double inscribed =
    param("robot_geometry.inscribed_radius", defaults.inscribed_radius).get();
  const double height = param("robot_geometry.height", defaults.height).get();
  check("robot_geometry.radius", radius, radius >= 0.0, ">= 0");
  check("robot_geometry.inscribed_radius", inscribed, inscribed >= 0.0, ">= 0");
  check("robot_geometry.height", height, height >= 0.0, ">= 0");

  const std::vector<double> footprint =
    param("robot_geometry.footprint", std::vector<double>{}).get();
  const bool finite = std::all_of(
    footprint.begin(), footprint.end(), [](double v) {return std::isfinite(v);});
  if (!finite || footprint.size() % 2 != 0 || (!footprint.empty() && footprint.size() < 6)) {
    errors.push_back(
      "robot_geometry.footprint (" + std::to_string(footprint.size()) +
      " values: empty, or x, y of 3 or more vertices)");
  } else if (!footprint.empty()) {
    std::vector<FootprintPoint> polygon;
    for (size_t i = 0; i + 1 < footprint.size(); i += 2) {
      polygon.push_back({footprint[i], footprint[i + 1]});
    }
    // A smaller radius may be on purpose (planning margins), but whatever uses it may let
    // the corners touch: the footprint itself is exact.
    const bool radius_given = param_given("robot_geometry.radius") ||
      radius != defaults.radius;
    if (radius_given && radius < footprint_radius(polygon) - 1e-9) {
      warn(
        "robot_geometry.radius = %.3f does not contain robot_geometry.footprint (%.3f): what "
        "uses the radius may let its corners touch obstacles", radius,
        footprint_radius(polygon));
    }
  }

  for (const auto & problem : errors) {
    error("Invalid parameter: %s", problem.c_str());
  }
  return errors.empty();
}

bool
SystemNode::check_stage_rates()
{
  bool valid = true;
  // The loop that runs a stage: rt_freq, or slow_freq for the slow one.
  auto check = [&](const char * node, const char * which, double rate, bool realtime) {
      const double loop = realtime ? rt_freq_ : slow_freq_;
      // (A rate that is no number at all is told by the plugin that reads it.)
      if (std::isfinite(rate) && rate > loop) {
        error(
          "Invalid parameter: %s runs its plugin at %s = %.1f Hz: above %s = %.1f Hz, the "
          "loop that runs it", node, which, rate, realtime ? "rt_freq" : "slow_freq", loop);
        valid = false;
      }
    };
  check("localizer_node", "rt_freq", localizer_node_->get_rt_frequency(), true);
  check("controller_node", "rt_freq", controller_node_->get_rt_frequency(), true);
  check("recovery_node", "rt_freq", recovery_node_->get_rt_frequency(), true);
  check("localizer_node", "freq", localizer_node_->get_frequency(), false);
  check("maps_manager_node", "freq", maps_manager_node_->get_frequency(), false);
  check("planner_node", "freq", planner_node_->get_frequency(), false);
  check("recovery_node", "freq", recovery_node_->get_frequency(), false);
  check("system_node", "stringview_freq", stringview_freq_, false);
  return valid;
}

void
SystemNode::supervise(crom::Cycle & cycle)
{
  // An unrecoverable problem, found by the recovery system: EasyNav ends.
  if (shutdown_requested_) {
    cycle.stop();
  }
}

crom::SequenceReport
SystemNode::run_rt(bool realtime)
{
  auto & sensors = *sensors_node_;
  auto & localizer = *localizer_node_;
  auto & controller = *controller_node_;
  auto & recovery = *recovery_node_;

  crom::Sequence sequence;
  sequence.add(
    sensors, crom::Inputs(), [&](crom::Cycle & cycle) {
      if (stop_) {
        cycle.stop();
      }
      sensors.cycle_rt(cycle);
    }).cycle(kRealTimeCycle);
  sequence.add(
    localizer, crom::Inputs(), [&](crom::Cycle & cycle) {
      localizer.cycle_rt(cycle);
    }).cycle(kRealTimeCycle).hz(localizer.get_rt_frequency());
  // It computes only with a recent robot pose, and recent perceptions if asked for: its
  // freshness contracts.
  sequence.add(
    controller, crom::Inputs(controller.pose_contract(), controller.perceptions_contract()),
    [&](crom::Cycle & cycle) {
      controller.cycle_rt(cycle);
    }).cycle(kRealTimeCycle).hz(controller.get_rt_frequency());
  // The recovery system may take over or override the command before it is published.
  sequence.add(
    recovery, crom::Inputs(), [&](crom::Cycle & cycle) {
      recovery.cycle_rt(cycle);
    }).cycle(kRealTimeCycle).hz(recovery.get_rt_frequency());
  // Selected, smoothed within the robot limits, and published.
  sequence.add(
    controller, crom::Inputs(), [&](crom::Cycle & cycle) {
      controller.publish_cmd_vel_rt(cycle);
    }).cycle(ControllerNode::kCommandCycle);

  auto schedule = crom::Schedule::hz(rt_freq_);
  // The signals are for the thread that started EasyNav.
  schedule.handle_signals(false);
  if (realtime) {
    schedule.realtime(crom::Realtime::IfPermitted);
  }
  return sequence.run(schedule);
}

crom::SequenceReport
SystemNode::run_slow()
{
  crom::Sequence sequence;
  sequence.add(
    *localizer_node_, crom::Inputs(), [&](crom::Cycle & cycle) {
      if (stop_) {
        cycle.stop();
      }
      localizer_node_->cycle(cycle);
    }).hz(localizer_node_->get_frequency());
  sequence.add(
    *maps_manager_node_, crom::Inputs(), [&](crom::Cycle & cycle) {
      maps_manager_node_->cycle(cycle);
    }).hz(maps_manager_node_->get_frequency());
  sequence.add(
    *planner_node_, crom::Inputs(), [&](crom::Cycle & cycle) {
      planner_node_->cycle(cycle);
    }).hz(planner_node_->get_frequency());
  // Last: the recovery system diagnoses what the cycle above just produced.
  sequence.add(
    *recovery_node_, crom::Inputs(), [&](crom::Cycle & cycle) {
      recovery_node_->cycle(cycle);
    }).hz(recovery_node_->get_frequency());
  // For people, after everything: what each topic says, as text.
  if (stringview_freq_ > 0.0) {
    sequence.add(
      *this, crom::Inputs(), [&](crom::Cycle & cycle) {
        if (views_) {
          views_->update(cycle);
        }
      }).cycle(kViewsCycle).hz(stringview_freq_);
  }
  auto schedule = crom::Schedule::hz(slow_freq_);
  // The signals are for the thread that started EasyNav.
  schedule.handle_signals(false);
  return sequence.run(schedule);
}

SystemNode::Result
SystemNode::run(std::optional<std::uint64_t> max_cycles)
{
  Result result;
  stop_ = false;

  // Before anything runs: what is wrong in the configuration is told, all of it.
  const bool parameters_valid = check_system_parameters();
  if (!parameters_valid || !check_stage_rates()) {
    result.ok = false;
    result.reason = "Invalid parameters";
    return result;
  }
  const bool realtime = param("use_real_time", true).get();

  // Why it ended otherwise, and what a loop threw.
  std::string failure;
  std::exception_ptr rt_exception, slow_exception, exception;

  if (state() == crom::State::Finalized) {
    result.ok = false;
    result.reason = "EasyNav was shut down";
    return result;
  }
  // Configured and activated before anything runs (from where it is): all of EasyNav, or
  // it does not start.
  const auto up = [this](crom::Transition transition, crom::State from) {
      return state() != from || make_transition(*this, transition);
    };
  if (!up(crom::Transition::Configure, crom::State::Unconfigured) ||
    !up(crom::Transition::Activate, crom::State::Inactive))
  {
    result.ok = false;
    result.reason = state() == crom::State::Unconfigured ?
      "Unable to configure EasyNav" : "Unable to activate EasyNav";
    error(result.reason);
    make_transition(*this, crom::Transition::Shutdown);
    return result;
  }

  std::thread rt_thread([&] {
      try {
        result.rt = run_rt(realtime);
      } catch (...) {
        rt_exception = std::current_exception();
        // Without its real-time loop EasyNav does not go on.
        crom::request_shutdown();
      }
    });
  // The slow work in a loop of its own: it never delays the fast one.
  std::thread slow_thread([&] {
      try {
        result.slow = run_slow();
      } catch (...) {
        slow_exception = std::current_exception();
        crom::request_shutdown();
      }
    });

  try {
    crom::Sequence sequence;
    // From here on the life cycle is asked from outside (`crom lifecycle set`).
    sequence.add(
      *this, crom::Inputs(), [&](crom::Cycle & cycle) {supervise(cycle);},
      [&](crom::Transition transition) {
        if (transition == crom::Transition::Shutdown) {
          // Shut down from outside: there is nothing left to run.
          crom::request_shutdown();
        }
        return on_transition(transition);
      });
    sequence.add(
      *sensors_node_, crom::Inputs(), [&](crom::Cycle & cycle) {
        sensors_node_->cycle(cycle);
      });
    sequence.add(
      *this, crom::Inputs(), [&](crom::Cycle & cycle) {
        apply_abort_request();
        if (goal_manager_) {
          goal_manager_->update(cycle);
        }
      }).cycle(kGoalsCycle);

    auto schedule = crom::Schedule::hz(freq_);
    if (max_cycles) {
      schedule.max_cycles(*max_cycles);
    }
    result.nort = sequence.run(schedule);
  } catch (...) {
    exception = std::current_exception();
  }

  // However this loop ended, the others end too, and then the robot is left stopped: the
  // controller brakes it when it is shut down.
  stop_ = true;
  crom::request_shutdown();
  rt_thread.join();
  slow_thread.join();
  crom::clear_shutdown();
  if (state() != crom::State::Finalized) {
    make_transition(*this, crom::Transition::Shutdown);
  }

  if (result.rt.whole.realtime) {
    info("The real-time loop ran with priority %d", *result.rt.whole.realtime);
  } else if (realtime && !rt_exception) {
    warn(
      "The real-time loop ran without real-time scheduling: the system does not allow it "
      "(ulimit -r, ulimit -l)");
  }

  for (const auto & thrown : {exception, rt_exception, slow_exception}) {
    if (!thrown || !failure.empty()) {
      continue;
    }
    try {
      std::rethrow_exception(thrown);
    } catch (const std::exception & e) {
      failure = e.what();
    } catch (...) {
      failure = "unknown exception";
    }
  }
  if (failure.empty() && is_shutdown_requested()) {
    failure = get_shutdown_reason();
  }
  result.ok = failure.empty();
  result.reason = failure;
  return result;
}

std::string
SystemNode::get_shutdown_reason() const
{
  std::lock_guard<std::mutex> lock(shutdown_reason_mutex_);
  return shutdown_reason_;
}

void
SystemNode::abort_mission(const std::string & reason)
{
  // Asked from the loop of the recovery system: kept for the goals stage, the only one
  // that touches the mission. The first reason is the one told.
  std::lock_guard<std::mutex> lock(abort_mutex_);
  if (!abort_reason_) {
    abort_reason_ = reason;
  }
}

void
SystemNode::apply_abort_request()
{
  std::optional<std::string> reason;
  {
    std::lock_guard<std::mutex> lock(abort_mutex_);
    reason.swap(abort_reason_);
  }
  if (reason && goal_manager_ && goal_manager_->get_state() == GoalManager::State::ACTIVE) {
    error("Mission aborted by recovery: %s", reason->c_str());
    goal_manager_->set_error(*reason);
  }
}

void
SystemNode::hold_mission_progress(bool hold)
{
  if (goal_manager_) {
    goal_manager_->set_progress_held(hold);
  }
}

void
SystemNode::request_shutdown(const std::string & reason)
{
  std::lock_guard<std::mutex> lock(shutdown_reason_mutex_);
  if (shutdown_requested_) {
    return;  // Latched: the first reason is kept
  }
  shutdown_reason_ = reason;
  shutdown_requested_ = true;
  fatal("Shutdown requested: %s", reason.c_str());
}
}  // namespace easynav
