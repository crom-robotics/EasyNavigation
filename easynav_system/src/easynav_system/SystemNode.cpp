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

namespace
{

// The whole NavState as text is for looking at it: a few readers, and room for it.
crom::Options navstate_options()
{
  crom::Options options = crom::Options::with_capacity(1024 * 1024);
  options.max_readers = 2;
  return options;
}

}  // namespace

SystemNode::SystemNode(const NodeArguments & arguments)
: NodeBase("system_node", arguments),
  nav_state_(std::make_shared<NavState>()),
  navstate_pub_(component().connect_out<std_msgs::msg::String>(
      "easynav_navstate", navstate_options()))
{
  NavState::register_printer<nav_msgs::msg::Goals>(
    [](const nav_msgs::msg::Goals & goals) {
      std::ostringstream ret;
      ret << "{ " << to_seconds(to_ns(goals.header.stamp)) << " } Goals " <<
        goals.goals.size() << " with :\n";
      for (const auto & goal : goals.goals) {
        ret << "\t--> (" << goal.pose.position.x << ", " << goal.pose.position.y << ")\n";
      }
      return ret.str();
    });

  controller_node_ = std::make_unique<ControllerNode>(arguments);
  localizer_node_ = std::make_unique<LocalizerNode>(arguments);
  maps_manager_node_ = std::make_unique<MapsManagerNode>(arguments);
  planner_node_ = std::make_unique<PlannerNode>(arguments);
  sensors_node_ = std::make_unique<SensorsNode>(arguments);
  recovery_node_ = std::make_unique<RecoveryManagerNode>(arguments);

  // EasyNav has one life cycle: this node's. The others follow it.
  for (auto * node : nodes()) {
    node->component().follow(component());
  }

  // What the recovery system may ask of EasyNav is asked of this node, while it lives.
  actions_ = std::shared_ptr<SystemActions>(this, [](SystemActions *) {});
  recovery_node_->set_system_actions(actions_);
}

SystemNode::~SystemNode()
{
  actions_.reset();
  shutdown();
}

std::vector<NodeBase *>
SystemNode::nodes()
{
  return {controller_node_.get(), localizer_node_.get(), maps_manager_node_.get(),
    planner_node_.get(), recovery_node_.get(), sensors_node_.get()};
}

bool
SystemNode::on_transition(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure: return configure();
    case crom::Transition::Activate: return activate();
    case crom::Transition::Deactivate: return deactivate();
    case crom::Transition::Cleanup: return cleanup();
    case crom::Transition::Shutdown:
      shutdown();
      return true;
  }
  return false;
}

bool
SystemNode::on_configure()
{
  if (!check_system_parameters()) {
    return false;
  }

  TFInfo tf_info;
  tf_info.tf_prefix = component().param("tf_prefix", tf_info.tf_prefix).get();
  tf_info.robot_frame = component().param("robot_frame", tf_info.robot_frame).get();
  tf_info.robot_footprint_frame =
    component().param("robot_footprint_frame", tf_info.robot_footprint_frame).get();
  tf_info.odom_frame = component().param("odom_frame", tf_info.odom_frame).get();
  tf_info.map_frame = component().param("map_frame", tf_info.map_frame).get();
  tf_info.world_frame = component().param("world_frame", tf_info.world_frame).get();
  set_tf_info(tf_info);
  tf_info = get_tf_info();

  component().info(
    "EasyNav configured with TFInfo: prefix='%s', map='%s', odom='%s', robot='%s', "
    "footprint='%s', world='%s'", tf_info.tf_prefix.c_str(), tf_info.map_frame.c_str(),
    tf_info.odom_frame.c_str(), tf_info.robot_frame.c_str(),
    tf_info.robot_footprint_frame.c_str(), tf_info.world_frame.c_str());

  configure_robot_geometry();

  // All of them, or none: one that cannot be configured leaves nobody half way.
  std::vector<NodeBase *> configured;
  for (auto * node : nodes()) {
    component().info("Configuring [%s]", node->get_name().c_str());
    if (!node->configure()) {
      component().error("Unable to configure [%s]", node->get_name().c_str());
      for (auto * done : configured) {
        done->cleanup();
      }
      return false;
    }
    configured.push_back(node);
  }

  // Kept across cleanup and configure: a reconfiguration does not lose the mission.
  if (!goal_manager_) {
    goal_manager_ = std::make_unique<GoalManager>(*nav_state_, component());
  } else {
    goal_manager_->read_parameters(*nav_state_);
  }
  return true;
}

bool
SystemNode::on_activate()
{
  std::vector<NodeBase *> activated;
  for (auto * node : nodes()) {
    component().info("Activating [%s]", node->get_name().c_str());
    if (!node->activate()) {
      component().error("Unable to activate [%s]", node->get_name().c_str());
      for (auto * done : activated) {
        done->deactivate();
      }
      return false;
    }
    activated.push_back(node);
  }
  return true;
}

bool
SystemNode::on_deactivate()
{
  // Whatever command was left in the NavState is not for when EasyNav works again.
  geometry_msgs::msg::TwistStamped stop;
  stop.header.stamp = to_stamp(component().now_ns());
  stop.header.frame_id = get_tf_info().robot_frame;
  nav_state_->set("cmd_vel", stop);

  bool all = true;
  for (auto * node : nodes()) {
    component().info("Deactivating [%s]", node->get_name().c_str());
    if (!node->deactivate()) {
      component().error("Unable to deactivate [%s]", node->get_name().c_str());
      all = false;
    }
  }
  return all;
}

bool
SystemNode::on_cleanup()
{
  bool all = true;
  for (auto * node : nodes()) {
    component().info("Cleaning up [%s]", node->get_name().c_str());
    if (!node->cleanup()) {
      component().error("Unable to clean up [%s]", node->get_name().c_str());
      all = false;
    }
  }
  // goal_manager_ is kept (see on_configure()).
  return all;
}

void
SystemNode::on_shutdown()
{
  // The controller first: it leaves the robot stopped.
  for (auto * node : nodes()) {
    node->shutdown();
  }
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
    geometry.*member = component().param(name, defaults.*member).get();
    // Explicitly configured: in the parameters, or changed while running.
    if (component().param_given(name) || geometry.*member != defaults.*member) {
      configured.insert(field);
    }
  }

  const std::vector<double> footprint =
    component().param("robot_geometry.footprint", std::vector<double>{}).get();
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
  component().info(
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

  rt_freq_ = component().param("rt_freq", 200.0).get();
  freq_ = component().param("freq", 200.0).get();
  check("rt_freq", rt_freq_, rt_freq_ > 0.0, "> 0");
  check("freq", freq_, freq_ > 0.0, "> 0");

  const RobotGeometry defaults;
  const double radius = component().param("robot_geometry.radius", defaults.radius).get();
  const double inscribed =
    component().param("robot_geometry.inscribed_radius", defaults.inscribed_radius).get();
  const double height = component().param("robot_geometry.height", defaults.height).get();
  check("robot_geometry.radius", radius, radius >= 0.0, ">= 0");
  check("robot_geometry.inscribed_radius", inscribed, inscribed >= 0.0, ">= 0");
  check("robot_geometry.height", height, height >= 0.0, ">= 0");

  const std::vector<double> footprint =
    component().param("robot_geometry.footprint", std::vector<double>{}).get();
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
    const bool radius_given = component().param_given("robot_geometry.radius") ||
      radius != defaults.radius;
    if (radius_given && radius < footprint_radius(polygon) - 1e-9) {
      component().warn(
        "robot_geometry.radius = %.3f does not contain robot_geometry.footprint (%.3f): what "
        "uses the radius may let its corners touch obstacles", radius,
        footprint_radius(polygon));
    }
  }

  for (const auto & error : errors) {
    component().error("Invalid parameter: %s", error.c_str());
  }
  return errors.empty();
}

bool
SystemNode::check_stage_rates()
{
  bool valid = true;
  auto check = [&](const char * node, const char * which, double rate, bool realtime) {
      const double loop = realtime ? rt_freq_ : freq_;
      // (A rate that is no number at all is told by the plugin that reads it.)
      if (std::isfinite(rate) && rate > loop) {
        component().error(
          "Invalid parameter: %s runs its plugin at %s = %.1f Hz: above %s = %.1f Hz, the "
          "loop that runs it", node, which, rate, realtime ? "rt_freq" : "freq", loop);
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
  return valid;
}

void
SystemNode::supervise(crom::Cycle & cycle)
{
  // An unrecoverable problem, found by the recovery system: EasyNav ends.
  if (shutdown_requested_) {
    cycle.stop();
    return;
  }

  // The whole NavState, only while somebody looks.
  if (navstate_pub_.readers() > 0) {
    std_msgs::msg::String msg;
    msg.data = nav_state_->debug_string();
    try {
      navstate_pub_.set(msg);
    } catch (const crom::Error & e) {
      static crom::Throttle rarely(5s);
      if (rarely()) {
        component().warn("The NavState could not be published: %s", e.what());
      }
    }
  }
}

crom::SequenceReport
SystemNode::run_rt(bool realtime)
{
  auto & sensors = *sensors_node_;
  auto & localizer = *localizer_node_;
  auto & controller = *controller_node_;
  auto & recovery = *recovery_node_;
  auto & nav_state = *nav_state_;

  crom::Sequence sequence;
  sequence.add(
    sensors.component(), crom::Inputs(), [&](crom::Cycle & cycle) {
      if (stop_) {
        cycle.stop();
      }
      sensors.cycle_rt(cycle, nav_state);
    }).cycle(kRealTimeCycle);
  sequence.add(
    localizer.component(), crom::Inputs(), [&](crom::Cycle & cycle) {
      localizer.cycle_rt(cycle, nav_state);
    }).cycle(kRealTimeCycle).hz(localizer.get_rt_frequency());
  sequence.add(
    controller.component(), crom::Inputs(), [&](crom::Cycle & cycle) {
      controller.cycle_rt(cycle, nav_state);
    }).cycle(kRealTimeCycle).hz(controller.get_rt_frequency());
  // The recovery system may take over or override the command before it is published.
  sequence.add(
    recovery.component(), crom::Inputs(), [&](crom::Cycle & cycle) {
      recovery.cycle_rt(cycle, nav_state);
    }).cycle(kRealTimeCycle).hz(recovery.get_rt_frequency());
  // Selected, smoothed within the robot limits, and published.
  sequence.add(
    controller.component(), crom::Inputs(), [&](crom::Cycle & cycle) {
      controller.publish_cmd_vel_rt(cycle, nav_state);
    }).cycle(ControllerNode::kCommandCycle);

  auto schedule = crom::Schedule::hz(rt_freq_);
  // The signals are for the thread that started EasyNav.
  schedule.handle_signals(false);
  if (realtime) {
    schedule.realtime(crom::Realtime::IfPermitted);
  }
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
  const bool realtime = component().param("use_real_time", true).get();

  // What a transition that cannot be made leaves to say, and what a loop threw.
  std::string failure;
  std::exception_ptr rt_exception, exception;

  std::thread rt_thread([&] {
      try {
        result.rt = run_rt(realtime);
      } catch (...) {
        rt_exception = std::current_exception();
        // Without its real-time loop EasyNav does not go on.
        crom::request_shutdown();
      }
    });

  try {
    auto & nav_state = *nav_state_;
    crom::Sequence sequence;
    sequence.add(
      component(), crom::Inputs(), [&](crom::Cycle & cycle) {supervise(cycle);},
      [&](crom::Transition transition) {
        const bool made = on_transition(transition);
        if (transition == crom::Transition::Shutdown) {
          // Shut down from outside: there is nothing left to run.
          crom::request_shutdown();
          return made;
        }
        const bool starting = transition == crom::Transition::Configure ||
        transition == crom::Transition::Activate;
        if (!made && starting && get_state() != State::ACTIVE && failure.empty()) {
          failure = transition == crom::Transition::Configure ?
          "Unable to configure EasyNav" : "Unable to activate EasyNav";
          component().error(failure);
          crom::request_shutdown();
        }
        return made;
      });
    sequence.add(
      sensors_node_->component(), crom::Inputs(), [&](crom::Cycle & cycle) {
        sensors_node_->cycle(cycle, nav_state);
      });
    sequence.add(
      localizer_node_->component(), crom::Inputs(), [&](crom::Cycle & cycle) {
        localizer_node_->cycle(cycle, nav_state);
      }).hz(localizer_node_->get_frequency());
    sequence.add(
      maps_manager_node_->component(), crom::Inputs(), [&](crom::Cycle & cycle) {
        maps_manager_node_->cycle(cycle, nav_state);
      }).hz(maps_manager_node_->get_frequency());
    sequence.add(
      component(), crom::Inputs(), [&](crom::Cycle & cycle) {
        if (goal_manager_) {
          goal_manager_->update(cycle, nav_state);
        }
      }).cycle(kGoalsCycle);
    sequence.add(
      planner_node_->component(), crom::Inputs(), [&](crom::Cycle & cycle) {
        planner_node_->cycle(cycle, nav_state);
      }).hz(planner_node_->get_frequency());
    // Last: the recovery system diagnoses what the cycle above just produced.
    sequence.add(
      recovery_node_->component(), crom::Inputs(), [&](crom::Cycle & cycle) {
        recovery_node_->cycle(cycle, nav_state);
      }).hz(recovery_node_->get_frequency());

    auto schedule = crom::Schedule::hz(freq_);
    if (max_cycles) {
      schedule.max_cycles(*max_cycles);
    }
    result.nort = sequence.run(schedule);
  } catch (...) {
    exception = std::current_exception();
  }

  // However this loop ended, the real-time one ends too, and then the robot is left
  // stopped: the controller brakes it when it is shut down.
  stop_ = true;
  crom::request_shutdown();
  rt_thread.join();
  crom::clear_shutdown();
  shutdown();

  if (result.rt.whole.realtime) {
    component().info("The real-time loop ran with priority %d", *result.rt.whole.realtime);
  } else if (realtime && !rt_exception) {
    component().warn(
      "The real-time loop ran without real-time scheduling: the system does not allow it "
      "(ulimit -r, ulimit -l)");
  }

  for (const auto & thrown : {exception, rt_exception}) {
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
  if (goal_manager_ && goal_manager_->get_state() == GoalManager::State::ACTIVE) {
    component().error("Mission aborted by recovery: %s", reason.c_str());
    goal_manager_->set_error(reason);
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
  component().fatal("Shutdown requested: %s", reason.c_str());
}

}  // namespace easynav
