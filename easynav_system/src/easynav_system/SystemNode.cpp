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
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <exception>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "crom/nav_msgs/msg/goals.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_system/RealTime.hpp"
#include "easynav_system/SystemNode.hpp"

namespace easynav
{

SystemNode::SystemNode(const NodeArguments & arguments)
: crom::Component(make_component("system_node", arguments))
{
  controller_node_ = std::make_unique<ControllerNode>(arguments);
  localizer_node_ = std::make_unique<LocalizerNode>(arguments);
  maps_manager_node_ = std::make_unique<MapsManagerNode>(arguments);
  planner_node_ = std::make_unique<PlannerNode>(arguments);
  sensors_node_ = std::make_unique<SensorsNode>(arguments);
  recovery_node_ = std::make_unique<RecoveryManagerNode>(arguments);

  // One navigation state for all of them: what each leaves there, the others find.
  nav_state_.use(state_);
  sensors_node_->use_nav_state(state_);
  localizer_node_->use_nav_state(state_);
  maps_manager_node_->use_nav_state(state_);
  planner_node_->use_nav_state(state_);
  controller_node_->use_nav_state(state_);
  recovery_node_->use_nav_state(state_);

  // The controller computes only with recent perceptions: when the latest valid one is of.
  controller_node_->set_perceptions_stamp(
    [points = std::make_shared<PointPerceptionsReader>()](const NavState & nav_state)
    -> std::optional<crom::Time> {
      std::optional<crom::Time> latest;
      for (const auto & perception : points->read(nav_state)) {
        if (perception->valid && (!latest || perception->stamp > *latest)) {
          latest = perception->stamp;
        }
      }
      return latest;
    });

  NavState::register_printer<crom::nav_msgs::msg::Goals>(
    [](const crom::nav_msgs::msg::Goals & goals) {
      std::ostringstream text;
      text << "{ " << to_time(goals.header.stamp).seconds() << " } Goals " <<
        goals.goals.size() << " with :\n";
      for (const auto & goal : goals.goals) {
        text << "\t--> (" << goal.pose.position.x << ", " << goal.pose.position.y << ")\n";
      }
      return text.str();
    });

  NavState::register_printer<SafetyChannelState>(
    [](const SafetyChannelState & state) {
      std::ostringstream text;
      const char * const lost = state.status_lost ? " (status lost)" : "";
      text << (state.protective_stop ? "protective stop" : "no stop") << lost;
      if (std::isfinite(state.max_linear_vel) || std::isfinite(state.max_angular_vel)) {
        text << ", speed limited to " << state.max_linear_vel << " m/s, " <<
          state.max_angular_vel << " rad/s";
      }
      return text.str();
    });

  // EasyNav has one life cycle: this node's, which the others follow with their code for
  // it. Going up in this order, going down in reverse: the controller stops the robot first.
  const auto follow = [this](auto & node) {
      node.follow(*this, [&node](crom::Transition t) {return node.on_transition(t);});
    };
  // The inputs of the sensors exist while they are configured: the trigger of their data
  // watches them then, and nothing before they go (CROM D-162).
  sensors_node_->follow(
    *this, [this](crom::Transition t) {
      // Before the chains are made there is no trigger yet: it takes the inputs there are.
      if (sensor_data_ && (t == crom::Transition::Cleanup || t == crom::Transition::Shutdown)) {
        sensor_data_.watch(crom::Inputs());
      }
      const bool done = sensors_node_->on_transition(t);
      if (sensor_data_ && done && t == crom::Transition::Configure) {
        sensor_data_.watch(sensors_node_->inputs());
      }
      return done;
    });
  follow(*maps_manager_node_);
  follow(*localizer_node_);
  follow(*planner_node_);
  follow(*recovery_node_);
  // The controller is the last to configure: then EasyNav as a whole is checked.
  controller_node_->follow(
    *this, [this](crom::Transition t) {
      return controller_node_->on_transition(t) &&
             (t != crom::Transition::Configure || on_configured());
    });

  make_abort_mailbox();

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
    return on_configure();
  }
  if (transition == crom::Transition::Activate) {
    safety_.on_activate();
    if (pending_reconfigure_) {
      // Asked while EasyNav was not active: it waited for this.
      when_quiet([this] {apply_pending_reconfigure();});
    }
  }
  // The other nodes do their part; the goal manager is kept (see on_configure()).
  return true;
}

bool
SystemNode::on_configure()
{
  // Its nodes declare their keys of the navigation state now (NavState::declare()).
  state_.seal(false);
  // Both, to report every error.
  const bool system_valid = check_system_parameters();
  const bool safety_valid = safety_.check_system(*this);
  if (!system_valid || !safety_valid || !check_heartbeat_rate() || !check_fixed_parameters()) {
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

  if (nav_state_freq_ > 0.0 && !nav_state_out_) {
    nav_state_out_ = connect_out<crom::std_msgs::msg::String>(kNavStateTopic);
  }
  if (!diagnostics_) {
    diagnostics_.emplace(*this);
  }

  // Kept across cleanup and configure: a reconfiguration does not lose the mission.
  if (!goal_manager_) {
    goal_manager_ = std::make_unique<GoalManager>(nav_state_.main(), *this);
  } else {
    goal_manager_->read_parameters(nav_state_.main());
  }
  return true;
}

bool
SystemNode::on_configured()
{
  if (!safety_.check_controller(*controller_node_)) {
    // It configured, and refuses now: CROM takes back the others, not the one that refuses.
    controller_node_->on_transition(crom::Transition::Cleanup);
    return false;
  }
  safety_.on_configured(get_all_nodes(), nav_state_.main());
  // Every key is declared: one made from now on is said (see supervise()).
  state_.seal(true);
  return true;
}

safety::Nodes
SystemNode::get_all_nodes()
{
  safety::Nodes nodes;
  for (crom::Component * node : std::initializer_list<crom::Component *>{this,
      controller_node_.get(), localizer_node_.get(), maps_manager_node_.get(),
      planner_node_.get(), sensors_node_.get(), recovery_node_.get()})
  {
    nodes[node->name()] = node;
  }
  return nodes;
}

std::string
SystemNode::get_configuration_dump()
{
  return safety::configuration_dump(get_all_nodes());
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
  nav_state_freq_ = param("nav_state_freq", 5.0).get();
  check("nav_state_freq", nav_state_freq_, nav_state_freq_ >= 0.0, ">= 0, 0: never");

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

  // It was the system's once: said, so that the command does not go out on the other topic
  // without anybody noticing.
  if (param_given("use_cmd_vel_stamped")) {
    errors.push_back(
      "system_node.use_cmd_vel_stamped (it is controller_node.use_cmd_vel_stamped now)");
  }

  for (const auto & problem : errors) {
    error("Invalid parameter: %s", problem.c_str());
  }
  return errors.empty();
}

bool
SystemNode::check_heartbeat_rate()
{
  // The heartbeat comes from the real-time chain: no more often than its cycles.
  const auto heartbeat = safety_.heartbeat_period();
  if (heartbeat && *heartbeat < crom::Schedule::hz(rt_freq_).period()) {
    error(
      "Invalid parameter: safety.heartbeat.period = %f s: shorter than the period of "
      "rt_freq = %.1f Hz, the chain that publishes it",
      std::chrono::duration<double>(*heartbeat).count(), rt_freq_);
    return false;
  }
  return true;
}

bool
SystemNode::check_step_rates()
{
  bool valid = true;
  // The chain that runs a step: rt_freq, or slow_freq for the slow one.
  auto check = [&](const char * node, const char * which, double rate, bool realtime) {
      const double chain = realtime ? rt_freq_ : slow_freq_;
      // (A rate that is no number at all is told by the plugin that reads it.)
      if (std::isfinite(rate) && rate > chain) {
        error(
          "Invalid parameter: %s runs its plugin at %s = %.1f Hz: above %s = %.1f Hz, the "
          "chain that runs it", node, which, rate, realtime ? "rt_freq" : "slow_freq", chain);
        valid = false;
      }
    };
  check("localizer_node", "rt_freq", localizer_node_->get_rt_frequency(), true);
  check("controller_node", "rt_freq", controller_node_->get_rt_frequency(), true);
  // The most often a plugin runs for new data: no less than its own rate, no more than its
  // chain (0: no limit but the chain).
  auto check_most = [&](const char * node, double most, double rate) {
      if (most == 0.0) {return;}
      if (!std::isfinite(most) || most < rate || most > rt_freq_) {
        error(
          "Invalid parameter: %s runs its plugin at most rt_max_freq = %.1f Hz: it must be "
          "between its rt_freq = %.1f Hz and rt_freq = %.1f Hz of the chain that runs it (0: no "
          "limit)", node, most, rate, rt_freq_);
        valid = false;
      }
    };
  check_most(
    "localizer_node", localizer_node_->get_rt_max_frequency(), localizer_node_->get_rt_frequency());
  check_most(
    "controller_node", controller_node_->get_rt_max_frequency(),
    controller_node_->get_rt_frequency());
  check("localizer_node", "freq", localizer_node_->get_frequency(), false);
  check("maps_manager_node", "freq", maps_manager_node_->get_frequency(), false);
  check("planner_node", "freq", planner_node_->get_frequency(), false);
  check("recovery_node", "freq", recovery_node_->get_frequency(), false);
  check("system_node", "nav_state_freq", nav_state_freq_, false);
  return valid;
}

void
SystemNode::supervise(crom::Cycle & cycle)
{
  // An unrecoverable problem, found by the recovery system: EasyNav ends.
  if (shutdown_requested_) {
    cycle.stop();
  }
  // A key made while EasyNav runs: who sets it did not declare it when configuring.
  if (const auto version = state_.keys_version(); version != keys_seen_) {
    keys_seen_ = version;
    for (const auto & key : state_.take_keys_made_late()) {
      warn(
        "NavState key \"%s\" was made while EasyNav runs: declare it when its part configures "
        "(NavState::declare()); making it allocates, and every reader looks its keys up again",
        key.c_str());
    }
  }
}

void
SystemNode::add_rt_steps(crom::Activity & rt)
{
  auto & sensors = *sensors_node_;
  auto & localizer = *localizer_node_;
  auto & controller = *controller_node_;
  auto & recovery = *recovery_node_;
  // The rates are part of the configuration: CROM asks for them each time EasyNav is
  // activated. A plugin that gives no limit runs for new data as often as the chain.
  const auto most = [this](double rate) {return rate > 0.0 ? rate : rt_freq_;};

  // Every step has its rate. Besides it, new data makes what follows run at once, in the
  // same cycle: the sensors say "perceptions", the localizer says "pose".
  perceptions_ = rt.trigger("perceptions");
  pose_ = rt.trigger("pose");

  // Safety first: what it finds (a protective stop of the safety channel, a robot pose too
  // old to move with) holds for the whole cycle. Nothing it waits for ever holds this step.
  rt.add(*this, &SystemNode::check_safety_rt)
  .cycle(kSafetyCycle);

  // The steps of the sensors and the localizer are theirs; what they raise is told here.
  auto & sense = rt.add(sensors, *this, &SystemNode::sense_rt)
    .cycle(kRealTimeCycle)
    .raises(perceptions_);
  // New data of a sensor wakes the chain for them at once, also between its cycles (CROM
  // D-156): from a reading to the command that reacts to it no longer waits for the next
  // cycle. As many times for data as the chain has cycles, besides those of the clock. On
  // the inputs of the sensors, whatever topics they read (D-162): those there are now, and
  // those of each new configuration (see the constructor).
  sensor_data_ = rt.trigger_on_ports("sensor_data", sensors.inputs());
  sense.on(sensor_data_);

  rt.add(localizer, *this, &SystemNode::locate_rt)
  .cycle(kRealTimeCycle)
  .hz([&localizer] {return localizer.get_rt_frequency();})
  .on(perceptions_).at_most([&localizer, most] {return most(localizer.get_rt_max_frequency());})
  .raises(pose_);

  rt.add(controller, &ControllerNode::cycle_rt)
  .cycle(kRealTimeCycle)
  .hz([&controller] {return controller.get_rt_frequency();})
  .on(perceptions_).on(pose_)
  .at_most([&controller, most] {return most(controller.get_rt_max_frequency());});

  // The recovery system may take over or override the command before it is published: in
  // every cycle, so that an emergency command is never later than one of them.
  rt.add(recovery, &RecoveryManagerNode::cycle_rt)
  .cycle(kRealTimeCycle);

  // Selected by priority, smoothed within the robot limits, and published.
  rt.add(controller, &ControllerNode::publish_cmd_vel_rt)
  .cycle(ControllerNode::kCommandCycle);

  // The heartbeat is of this chain: if its cycles stop, so does the heartbeat.
  rt.add(*this, &SystemNode::beat_rt)
  .cycle(kHeartbeatCycle)
  .hz([this] {return safety_.heartbeat_rate();});
}

void
SystemNode::add_activities(std::optional<std::uint64_t> max_cycles)
{
  // The work at freq that needs no order: each an activity of its node, in its thread.
  auto supervision = crom::hz(freq_);
  if (max_cycles) {
    supervision.max_cycles(*max_cycles);
  }
  activity(kSuperviseCycle, supervision, &SystemNode::supervise);
  // The receiver of the aborts and the outputs of the goals are this activity's: the mission
  // is touched only here.
  activity(
    kGoalsCycle,
    crom::hz(freq_).inputs(aborts_->receiver)
    .outputs(goal_manager_->control_output(), goal_manager_->info_output()),
    &SystemNode::follow_goals);
  sensors_node_->activity(kSenseCycle, crom::hz(freq_), &SensorsNode::cycle);
}

void
SystemNode::add_slow_steps(crom::Activity & slow)
{
  auto & localizer = *localizer_node_;
  auto & maps = *maps_manager_node_;
  auto & planner = *planner_node_;
  auto & recovery = *recovery_node_;

  slow.add(localizer, &LocalizerNode::cycle)
  .hz([&localizer] {return localizer.get_frequency();});

  slow.add(maps, &MapsManagerNode::cycle)
  .hz([&maps] {return maps.get_frequency();});

  // New goals make the planner plan at once, besides its rate.
  goals_ = slow.trigger("goals");
  slow.add(*this, &SystemNode::watch_goals)
  .cycle(kGoalsWatchCycle)
  .raises(goals_);

  slow.add(planner, &PlannerNode::cycle)
  .hz([&planner] {return planner.get_frequency();})
  .on(goals_);

  // Last: the recovery system diagnoses what the cycle above just produced.
  slow.add(recovery, &RecoveryManagerNode::cycle)
  .hz([&recovery] {return recovery.get_frequency();});

  // For people, after everything: the navigation state as text (at 0, never).
  slow.add(*this, &SystemNode::tell_nav_state)
  .cycle(kNavStateCycle)
  .hz([this] {return nav_state_freq_ > 0.0 ? nav_state_freq_ : slow_freq_;});
}

void
SystemNode::sense_rt(crom::Cycle & cycle)
{
  if (sensors_node_->cycle_rt(cycle)) {
    perceptions_.raise();
  }
}

void
SystemNode::locate_rt(crom::Cycle & cycle)
{
  localizer_node_->cycle_rt(cycle);
  pose_.raise();
}

void
SystemNode::beat_rt(crom::Cycle & cycle)
{
  safety_.beat(cycle.now());
}

void
SystemNode::follow_goals(crom::Cycle & cycle)
{
  apply_abort_request();
  if (goal_manager_) {
    goal_manager_->update(cycle, nav_state_.begin());
  }
}

void
SystemNode::watch_goals(crom::Cycle &)
{
  if (const auto changes = watched_.changes("goals"); changes != goals_seen_) {
    goals_seen_ = changes;
    goals_.raise();
  }
}

void
SystemNode::check_safety_rt(crom::Cycle & cycle)
{
  auto & nav_state = nav_state_.begin_rt();
  const bool found = safety_.cycle_rt(nav_state, cycle.now());
  const bool late = safety_.watch_rt_loop(nav_state, cycle.deadline_misses(), cycle.skipped());
  // What it says when something changes goes on "diagnostics" too.
  if (!diagnostics_ || !(found || late)) {
    return;
  }
  for (const auto * status : safety_.statuses()) {
    if (status != nullptr) {
      diagnostics_->report(*status);
    }
  }
  diagnostics_->publish(cycle.now());
}

void
SystemNode::tell_nav_state(crom::Cycle &)
{
  // Only while somebody reads it: making the text is not free.
  if (nav_state_freq_ <= 0.0 || !nav_state_out_ || nav_state_out_.readers() == 0) {
    return;
  }
  told_.begin_cycle();
  crom::std_msgs::msg::String text;
  text.data = told_.debug_string();
  nav_state_out_.set(text);
}

SystemNode::Result
SystemNode::run(std::optional<std::uint64_t> max_cycles)
{
  Result result;

  // Before anything runs: what is wrong in the configuration is told, all of it.
  const bool parameters_valid = check_system_parameters();
  if (!parameters_valid || !check_step_rates()) {
    result.ok = false;
    result.reason = "Invalid parameters";
    return result;
  }
  const bool realtime = param("use_real_time", true).get();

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
  const bool configured = up(crom::Transition::Configure, crom::State::Unconfigured);
  // Before activating: the robot never moves if EasyNav does not fit in its system...
  const std::string misfit = configured ? check_system_file() : "";
  // ...nor if the memory cannot be locked.
  std::string lock_error;
  if (configured && misfit.empty() && safety_.is_memory_lock_requested()) {
    lock_error = lock_memory();
    if (lock_error.empty()) {
      info("[safety.lock_memory] Memory locked");
    }
  }
  const bool locked = lock_error.empty();
  if (!configured || !misfit.empty() || !locked || !up(crom::Transition::Activate,
      crom::State::Inactive))
  {
    result.ok = false;
    if (!misfit.empty()) {
      result.reason = "[safety.system_file] " + misfit;
    } else if (!locked) {
      result.reason = "[safety.lock_memory] Unable to lock memory: " + lock_error;
    } else {
      result.reason = state() == crom::State::Unconfigured ?
        "Unable to configure EasyNav" : "Unable to activate EasyNav";
    }
    error(result.reason);
    make_transition(*this, crom::Transition::Shutdown);
    return result;
  }

  // It runs until something ends it; a reconfiguration does not (see
  // ask_reconfigure()). Not at all if the program was already asked to stop (Ctrl-C).
  std::string failure;
  if (crom::ok()) {
    fixed_while_running_ = fixed_parameters();
    run_once(max_cycles, realtime, result, failure);
    fixed_while_running_.reset();
  }
  // A request nobody applied is not left for a later run.
  pending_reconfigure_.reset();

  // However the run ended, the robot is left stopped: the controller brakes it when it
  // is shut down.
  if (state() != crom::State::Finalized) {
    make_transition(*this, crom::Transition::Shutdown);
  }

  if (result.rt.whole.realtime) {
    info("The real-time chain ran with priority %d", *result.rt.whole.realtime);
  } else if (realtime && failure.empty()) {
    warn(
      "The real-time chain ran without real-time scheduling: the system does not allow it "
      "(ulimit -r, ulimit -l)");
  }
  if (result.rt.whole.allocations > 0) {
    // The first cycles make what the others use: a few are always there.
    info(
      "The real-time chain allocated memory %" PRIu64 " times in %" PRIu64 " cycles",
      result.rt.whole.allocations, result.rt.whole.steps);
  }
  if (failure.empty() && is_shutdown_requested()) {
    failure = get_shutdown_reason();
  }
  result.ok = failure.empty();
  result.reason = failure;
  return result;
}

std::string
SystemNode::check_system_file()
{
  // A process that describes itself is part of the check of another one.
  if (!safety_.is_safety_mode() || is_describing_itself()) {return "";}
  if (!system_check_) {return "Nobody gave the check of the system";}
  const auto & file = safety_.system_file();
  info("[safety.system_file] Checking EasyNav against %s", file.c_str());
  const auto found = system_check_(file, safety_.system_process());
  if (!found.ok) {
    return "EasyNav does not fit in the system of the robot (" + file + "):\n" + found.report;
  }
  info("[safety.system_file] EasyNav fits in the system of the robot: %s", found.report.c_str());
  return "";
}

void
SystemNode::make_abort_mailbox()
{
  // The old one gone first: a new one with the same name.
  aborts_.reset();
  aborts_ = std::make_unique<Aborts>(8);
}

void
SystemNode::run_once(
  std::optional<std::uint64_t> max_cycles, bool realtime, Result & result, std::string & failure)
{
  // Its ends are of this run: a run after this one makes others.
  make_abort_mailbox();
  // The real-time chain: its steps in a fixed order, each at its rate, in real time.
  auto rt_schedule = crom::Schedule::hz(rt_freq_);
  if (realtime) {
    // In safety mode, real time or nothing runs.
    rt_schedule.realtime(
      safety_.is_safety_mode() ? crom::Realtime::Required : crom::Realtime::IfPermitted);
  }
  // A step held for want of fresh data is never silent: which input, and since when.
  rt_schedule.on_stale(crom::Miss::Warn, 15);
  // A cycle that does not end within its period is late: CROM counts it and says it. In
  // safety mode, too many late ones end the run, and EasyNav with it.
  if (safety_.is_safety_mode()) {
    rt_schedule.on_miss(
      crom::Miss::Stop, safety_.max_late_cycles(), safety_.late_cycles_window());
  }
  // A step that allocates memory may wait for whoever has the heap: CROM counts it and says it
  // (system_main watches them). In safety mode too: what stops EasyNav is a cycle that is late,
  // whatever made it so, never an allocation that kept the deadline.
  rt_schedule.on_alloc(crom::Miss::Warn);
  crom::Activity rt("rt", rt_schedule);
  add_rt_steps(rt);
  // The slow work in a chain of its own: it never delays the rest.
  crom::Activity slow("slow", crom::hz(slow_freq_));
  add_slow_steps(slow);

  try {
    // The activities of this node and of the sensors, and the two chains, each in a thread
    // CROM makes; nobody here writes a thread (D-87, D-161). When one ends, all end. This
    // thread drives the life cycle of EasyNav, asked from outside from here on (`crom
    // lifecycle set`): no step is in progress while a transition is made, and the real-time
    // chain never waits for one.
    add_activities(max_cycles);
    // The navigation state is theirs: the activities of both components and the two chains,
    // which have steps of every node.
    state_.used_by(*this);
    state_.used_by(*sensors_node_);
    const auto reports = crom::run(*this, *sensors_node_, rt, slow);
    result.supervise = reports.activities[0];
    result.goals = reports.activities[1];
    result.sense = reports.activities[2];
    result.rt = reports.chains[0];
    result.slow = reports.chains[1];
    // What CROM counted of the real-time chain: late cycles that ended the run end EasyNav.
    // Nothing runs now: the view and the diagnostics of the safety step are free.
    failure = safety_.on_rt_loop_ended(nav_state_.begin_rt(), result.rt.whole);
    if (const auto * status = safety_.rt_status(); status != nullptr && diagnostics_) {
      diagnostics_->report(*status);
      diagnostics_->publish(now());
    }
    if (!failure.empty()) {
      request_shutdown(failure);
    }
  } catch (const std::exception & e) {
    failure = e.what();
  } catch (...) {
    failure = "unknown exception";
  }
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
  // Asked from a chain of the recovery system (slow or real time): sent to the goals
  // activity, the only one that touches the mission. Never waits.
  crom::std_msgs::msg::String message;
  message.data = reason;
  if (!aborts_ || !aborts_->sender.send(message)) {
    error("Mission abort not delivered (too many at once): %s", reason.c_str());
  }
}

void
SystemNode::apply_abort_request()
{
  // The first reason is the one told; the others arrived for the same mission.
  std::optional<std::string> reason;
  aborts_->receiver.drain(
    [&](const crom::std_msgs::msg::String & message) {
      if (!reason) {
        reason = message.data;
      }
    });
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

bool
SystemNode::request_reconfigure(
  const std::vector<ParameterChange> & changes, const std::string & reason)
{
  if (!safety_.allows_reconfiguration(reason)) {
    return false;
  }
  // What cannot be is refused at once, and EasyNav goes on undisturbed.
  if (!are_known(changes, reason)) {
    return false;
  }
  for (const auto & change : changes) {
    if (change.node == name() && fixed_while_running_ &&
      fixed_while_running_->count(change.setting.name()) > 0)
    {
      error(
        "Reconfiguration rejected (%s): %s cannot change while EasyNav runs",
        reason.c_str(), change.setting.name().c_str());
      return false;
    }
  }
  // A newer request replaces a pending one.
  ask_reconfigure({changes, false, reason});
  return true;
}

bool
SystemNode::request_restore_parameters(const std::string & reason)
{
  if (!safety_.allows_reconfiguration(reason)) {
    return false;
  }
  ask_reconfigure({{}, true, reason});
  return true;
}

void
SystemNode::ask_reconfigure(ReconfigureRequest request)
{
  // A newer request replaces a pending one.
  const bool asked = pending_reconfigure_.has_value();
  pending_reconfigure_ = std::move(request);
  if (asked) {
    return;
  }
  // Done by CROM between cycles, with no step in progress and every chain in its place: what
  // is asked from outside meanwhile (a shutdown) waits for it.
  when_quiet([this] {apply_pending_reconfigure();});
}

void
SystemNode::apply_pending_reconfigure()
{
  // Taken down by somebody meanwhile: it stays pending until they activate EasyNav again
  // (see on_transition()), and never activates it itself.
  if (!pending_reconfigure_ || state() != crom::State::Active) {
    return;
  }
  ReconfigureRequest pending = std::move(*pending_reconfigure_);
  pending_reconfigure_.reset();
  // Neither the new values nor the previous ones work: EasyNav ends.
  if (!is_shutdown_requested() && !apply_reconfigure(std::move(pending))) {
    make_transition(*this, crom::Transition::Shutdown);
  }
}

bool
SystemNode::are_known(const std::vector<ParameterChange> & changes, const std::string & reason)
{
  for (const auto & change : changes) {
    crom::Component * const node = find_node(change.node);
    if (node == nullptr) {
      error(
        "Reconfiguration rejected (%s): no node [%s] in EasyNav, for its parameter [%s]",
        reason.c_str(), change.node.c_str(), change.setting.name().c_str());
      return false;
    }
    if (state() != crom::State::Active) {
      continue;  // Its plugins may not have declared their parameters: known when applied.
    }
    const auto names = node->param_names();
    if (std::find(names.begin(), names.end(), change.setting.name()) == names.end()) {
      error(
        "Reconfiguration rejected (%s): no parameter [%s] in [%s]", reason.c_str(),
        change.setting.name().c_str(), change.node.c_str());
      return false;
    }
  }
  return true;
}

SystemNode::FixedParameters
SystemNode::fixed_parameters()
{
  // The rate of a chain (its deadline), its reaction to late cycles, and whether it runs in
  // real time are CROM's to keep for as long as it runs.
  static const std::vector<std::string> names {
    "rt_freq", "freq", "slow_freq", "use_real_time", "safety.mode", "safety.lock_memory",
    "safety.rt_monitor.max_late_cycles", "safety.rt_monitor.window"};
  const auto values = param_values();
  FixedParameters fixed;
  for (const auto & name : names) {
    if (const auto value = values.find(name); value != values.end()) {
      fixed.insert(*value);
    }
  }
  return fixed;
}

bool
SystemNode::check_fixed_parameters()
{
  if (!fixed_while_running_) {
    return true;
  }
  bool same = true;
  for (const auto & [name, value] : fixed_parameters()) {
    if (const auto was = fixed_while_running_->find(name);
      was != fixed_while_running_->end() && was->second != value)
    {
      error(
        "Invalid parameter: %s cannot change while EasyNav runs: start it again with the new "
        "value", name.c_str());
      same = false;
    }
  }
  return same;
}

std::vector<std::string>
SystemNode::get_reconfigured_parameters() const
{
  std::vector<std::string> changed;
  for (const auto & [key, original] : original_parameters_) {
    changed.push_back(key);
  }
  return changed;
}

crom::Component *
SystemNode::find_node(const std::string & name)
{
  const auto nodes = get_all_nodes();
  const auto node = nodes.find(name);
  return node != nodes.end() ? node->second : nullptr;
}

crom::ParamSetting
SystemNode::set_parameter(crom::Component & node, const crom::ParamSetting & setting)
{
  // Declared as the node declares it (a value of that type), or CROM refuses it.
  return std::visit(
    [&](const auto & value) {
      auto parameter = node.param(setting.name(), value);
      crom::ParamSetting previous(setting.name(), parameter.get());
      parameter.set(value);
      return previous;
    }, setting.value());
}

bool
SystemNode::apply_reconfigure(ReconfigureRequest request)
{
  std::vector<ParameterChange> changes = std::move(request.changes);
  if (request.restore) {
    changes.clear();
    for (const auto & [key, original] : original_parameters_) {
      changes.push_back(original);
    }
  }
  if (changes.empty()) {
    return true;  // Nothing to change: EasyNav goes on as it is.
  }

  if (!are_known(changes, request.reason)) {
    return true;  // All or nothing: EasyNav goes on as it is.
  }

  warn("Reconfiguring EasyNav: %s", request.reason.c_str());
  // Down first: the values are set with nothing configured, and what they were is kept.
  if (state() == crom::State::Active) {
    make_transition(*this, crom::Transition::Deactivate);
  }
  if (state() == crom::State::Inactive) {
    make_transition(*this, crom::Transition::Cleanup);
  }
  if (state() != crom::State::Unconfigured) {
    request_shutdown("unable to reconfigure (" + request.reason + "): EasyNav did not go down");
    return false;
  }

  std::vector<ParameterChange> previous;
  bool all_set = true;
  for (const auto & change : changes) {
    try {
      previous.push_back({change.node, set_parameter(*find_node(change.node), change.setting)});
    } catch (const std::exception & e) {
      error(
        "Unable to set [%s/%s]: %s", change.node.c_str(), change.setting.name().c_str(),
        e.what());
      all_set = false;
    }
  }

  if (!all_set || !restart_with({})) {
    error("Reconfiguration failed, restoring the previous values");
    if (!restart_with(previous)) {
      request_shutdown("unable to reconfigure (" + request.reason + ") or restore");
      return false;
    }
    return true;
  }

  if (request.restore) {
    original_parameters_.clear();
  } else {
    // Only the value before the first change is the original one.
    for (const auto & value : previous) {
      original_parameters_.emplace(value.node + "/" + value.setting.name(), value);
    }
  }
  // No step is in progress: the view of the goals activity is free, and what it says is this
  // node's.
  nav_state_.begin().set(kReconfiguredKey, get_reconfigured_parameters());
  return true;
}

bool
SystemNode::restart_with(const std::vector<ParameterChange> & changes)
{
  if (state() == crom::State::Active) {
    make_transition(*this, crom::Transition::Deactivate);
  }
  if (state() == crom::State::Inactive) {
    make_transition(*this, crom::Transition::Cleanup);
  }
  if (state() != crom::State::Unconfigured) {
    return false;
  }

  bool all_set = true;
  for (const auto & change : changes) {
    try {
      set_parameter(*find_node(change.node), change.setting);
    } catch (const std::exception & e) {
      error(
        "Unable to set [%s/%s]: %s", change.node.c_str(), change.setting.name().c_str(),
        e.what());
      all_set = false;
    }
  }

  // Up again, all of EasyNav or nothing; its rates are checked as when it starts.
  try {
    return all_set && check_system_parameters() &&
           make_transition(*this, crom::Transition::Configure) && check_step_rates() &&
           make_transition(*this, crom::Transition::Activate);
  } catch (const std::exception & e) {
    error("EasyNav could not be configured again: %s", e.what());
    return false;
  }
}
}  // namespace easynav
