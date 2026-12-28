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
/// \brief Declaration of the SystemNode class, which puts EasyNav together and runs it.

#ifndef EASYNAV_SYSTEM__SYSTEMNODE_HPP_
#define EASYNAV_SYSTEM__SYSTEMNODE_HPP_

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_core/Transitions.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_localizer/LocalizerNode.hpp"
#include "easynav_maps_manager/MapsManagerNode.hpp"
#include "easynav_planner/PlannerNode.hpp"
#include "easynav_recovery/RecoveryManagerNode.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_system/GoalManager.hpp"
#include "easynav_system/SystemCheck.hpp"
#include "easynav_system/safety/SafetySupervisor.hpp"
#include "crom/std_msgs/msg/string.hpp"

namespace easynav
{

/**
 * @class SystemNode
 * @brief EasyNav as a whole: the component "system_node", the six nodes it puts together,
 * the navigation state they share, and what runs them: three activities and two chains.
 *
 * **One life cycle.** EasyNav is configured, activated, deactivated and shut down as one:
 * every node is a CROM component, this one leads the group (`crom lifecycle set
 * /system_node ...`) and the others follow it, each with its code for the transitions.
 * CROM runs that code: going up this node first and then sensors, maps manager, localizer,
 * planner, recovery and controller, all or none; going down in reverse order (the
 * controller first, which leaves the robot stopped), once no step of EasyNav is running.
 *
 * **One navigation state.** What the nodes and their plugins share is in the navigation
 * state (NavState), by key: the pose of the robot, the maps, the goals, the path, the
 * command. Each key is a shared state of CROM: reading it never waits and never copies, and
 * a step works on the values there were when it began, whatever another thread writes
 * meanwhile. It is told as text on "easynav_navstate" while somebody reads it. Topics are
 * for what comes from outside and goes outside: sensors, goals, the command, what a person
 * looks at.
 *
 * **The schedule in sight (CROM D-161).** run() gives CROM what runs, each in a thread CROM
 * makes: activities, a step of one node at its rate, for the work that needs no order; and
 * chains, steps of several nodes that run one after the other in every cycle, each at its
 * own rate, where the order matters. CROM keeps the rates without drift, counts every cycle
 * that ran, was late or was skipped, and traces when each step ran: `crom ps` and
 * `crom trace` show the schedule EasyNav really keeps.
 *
 *     the chain rt, in real time ("use_real_time"), "rt_freq" times per second:
 *       /system_node:safety      every cycle     may the robot move? (safety channel, robot pose)
 *       /system_node:heartbeat   its period      "easynav_heartbeat", if it has a period
 *       /sensors_node:rt         every cycle     the sensors are read     raises "perceptions"
 *       /localizer_node:rt       <loc>.rt_freq   where the robot is       on it; raises "pose"
 *       /controller_node:rt      <ctrl>.rt_freq  the command is computed  on both
 *       /recovery_node:rt        every cycle     the recovery system has its say
 *       /controller_node:cmd_vel every cycle     the command is selected, smoothed, sent
 *
 *     activities, "freq" times per second, each in its thread:
 *       /system_node:supervise   supervision
 *       /system_node:goals       goals: requests, progress, arrival
 *       /sensors_node:sense      points for whoever looks
 *
 *     the chain slow, "slow_freq" times per second (work that takes long never delays the
 *     others; the recovery system looks at what the steps before it just made):
 *       /localizer_node          <loc>.freq      localization that is not real-time
 *       /maps_manager_node       <map>.freq      the maps
 *       /system_node:goals_watch every cycle     new goals?               raises "goals"
 *       /planner_node            <plan>.freq     the path to the goals    on it
 *       /recovery_node           <rec>.freq      the recovery system looks at it all
 *       /system_node:nav_state   nav_state_freq  the navigation state as text
 *
 * A real-time cycle must end within its period, its deadline: CROM counts the late ones and
 * says them, and in safety mode too many of them end the run.
 *
 * Every step runs when the schedule says, and three of them also at once when there is
 * something new to work on (triggers of CROM: in the same cycle and in order, never a
 * callback): the localizer when a sensor has new data ("<sensor>.trigger", true by
 * default), the controller then and whenever the localizer ran, and the planner when the
 * goals change. "<plugin>.rt_max_freq" is the most often the localizer or the controller
 * run that way (0: as often as their chain).
 *
 * It is also what the recovery system asks things of (SystemActions).
 *
 * Safety ("safety.*" parameters, configuration hash, heartbeat, safety channel, age of
 * the robot pose, late real-time cycles): safety::SafetySupervisor.
 */
class SystemNode : public crom::Component, public SystemActions
{
public:
  /// @brief The name of the activity of this node that attends the goals.
  static constexpr char kGoalsCycle[] = "goals";

  /// @brief The name of the activity of this node that supervises the run.
  static constexpr char kSuperviseCycle[] = "supervise";

  /// @brief The name of the activity of the sensors node that reads its sensors at freq.
  static constexpr char kSenseCycle[] = "sense";

  /// @brief The name of the cycles of this node that tell the planner the goals changed.
  static constexpr char kGoalsWatchCycle[] = "goals_watch";

  /// @brief The name of the cycles of this node that check, first in the real-time chain,
  /// what the rest of the cycle counts on (the age of the robot pose).
  static constexpr char kSafetyCycle[] = "safety";

  /// @brief The name of the cycles of this node that publish the heartbeat, on
  /// safety::kHeartbeatTopic, from the real-time chain.
  static constexpr char kHeartbeatCycle[] = "heartbeat";

  /// @brief The name of the cycles of this node that tell the navigation state as text, on
  /// kNavStateTopic, "nav_state_freq" times per second (0: never), while somebody reads it.
  static constexpr char kNavStateCycle[] = "nav_state";

  /// @brief Where the navigation state is told as text (std_msgs/String): every key with
  /// its value, as its printer shows it. What the TUI and `ros2 easynav nav_state` read.
  static constexpr char kNavStateTopic[] = "easynav_navstate";

  /// @brief The key of the navigation state (a list of texts) that says the parameters
  /// changed by a reconfiguration and not restored yet, each as "<node>/<parameter>".
  static constexpr char kReconfiguredKey[] = "reconfigured_parameters";

  /// @brief How a run of EasyNav ended.
  struct Result
  {
    /// Whether it ended in order: asked to stop, or after the cycles it was given.
    bool ok {true};
    /// Why it ended otherwise.
    std::string reason;
    /// What each activity did, each in a thread of its own at freq: the supervision and the
    /// goals of this node, and the reading of the sensors.
    crom::RunReport supervise;
    crom::RunReport goals;
    crom::RunReport sense;
    /// What each chain did, as a whole and each of its steps, in order: the real-time one
    /// (safety, sensors, localizer, controller, recovery, command, heartbeat) and the slow
    /// one (localizer, maps, the watch of the goals, planner, recovery, the navigation state
    /// as text), so that heavy work never delays the rest.
    crom::ChainReport rt;
    crom::ChainReport slow;
  };

  /// @param arguments The command line every component of EasyNav takes its parameters
  /// from; none: the one of the process.
  explicit SystemNode(const NodeArguments & arguments = std::nullopt);
  ~SystemNode() override;

  SystemNode(const SystemNode &) = delete;
  SystemNode & operator=(const SystemNode &) = delete;

  /**
   * @brief Runs EasyNav: configures it, activates it and runs its activities and its two
   * chains until it is told to stop (SIGINT, SIGTERM, a shutdown of its life cycle, a request
   * of the recovery system), and then leaves the robot stopped.
   * @param max_cycles For tests: ends after this many cycles of the supervision.
   */
  Result run(std::optional<std::uint64_t> max_cycles = std::nullopt);

  /**
   * @brief How EasyNav is checked against the system of its robot. In safety mode run() does
   * it before activating, and nothing moves unless it passes: without a check, neither.
   */
  void set_system_check(SystemCheck check) {system_check_ = std::move(check);}

  /**
   * @brief The code of this node for a transition of EasyNav's life cycle; CROM runs the
   * code of the other nodes after it (going up) or before it (going down).
   * @return Whether it accepts the transition.
   */
  bool on_transition(crom::Transition transition) override;

  /// @brief Whether a shutdown was requested (see request_shutdown()).
  [[nodiscard]] bool is_shutdown_requested() const {return shutdown_requested_;}

  /// @brief Reason of the shutdown request; empty if none.
  [[nodiscard]] std::string get_shutdown_reason() const;

  /// @brief Aborts the active mission, if any (SystemActions).
  void abort_mission(const std::string & reason) override;

  /// @brief Holds or releases the mission's progress (SystemActions).
  void hold_mission_progress(bool hold) override;

  /// @brief Requests EasyNav to terminate (SystemActions). The reason is kept, and
  /// run() ends with it.
  void request_shutdown(const std::string & reason) override;

  /// @brief Asks for parameters to be changed and EasyNav reconfigured (SystemActions):
  /// applied by run() once the cycles in progress end, if EasyNav is active, or else when it
  /// is activated. Rejected whole if a node or a parameter does not exist (one is known once
  /// EasyNav was configured), and in safety mode.
  bool request_reconfigure(
    const std::vector<ParameterChange> & changes, const std::string & reason) override;

  /// @brief Asks for the parameters changed to be restored (SystemActions); rejected in
  /// safety mode.
  bool request_restore_parameters(const std::string & reason) override;

  /// @brief The parameters changed and not restored yet (SystemActions). Also in the
  /// navigation state, once a reconfiguration was applied: kReconfiguredKey.
  [[nodiscard]] std::vector<std::string> get_reconfigured_parameters() const override;

  /// @brief Whether a reconfiguration was asked for and not applied yet.
  [[nodiscard]] bool is_reconfigure_pending() const {return pending_reconfigure_.has_value();}

  /// @brief Safety mode, memory lock and configuration hash, as of the last configure.
  [[nodiscard]] const safety::SafetySupervisor & get_safety() const {return safety_;}

  /// @brief Every EasyNav parameter, one "node/parameter (type) = value" per line, sorted.
  /// Not while EasyNav runs: the nodes are asked.
  [[nodiscard]] std::string get_configuration_dump();

  /// @brief The navigation state of EasyNav: the one every node works on. To look at it
  /// from outside the nodes (a test, a tool), make a view of your own: `nav_state().view(..)`.
  [[nodiscard]] NavState & nav_state() {return state_;}

  ControllerNode & controller_node() {return *controller_node_;}
  LocalizerNode & localizer_node() {return *localizer_node_;}
  MapsManagerNode & maps_manager_node() {return *maps_manager_node_;}
  PlannerNode & planner_node() {return *planner_node_;}
  SensorsNode & sensors_node() {return *sensors_node_;}
  RecoveryManagerNode & recovery_node() {return *recovery_node_;}

private:
  bool on_configure();

  // Once every node configured: the safety checks of the whole, and its fingerprint.
  bool on_configured();

  // In safety mode: empty if this EasyNav fits in the system of its robot, or why not.
  std::string check_system_file();
  SystemCheck system_check_;

  // This node and the others, by name.
  safety::Nodes get_all_nodes();

  // Safety checks, configuration hash.
  safety::SafetySupervisor safety_;

  // Reads "robot_geometry.*" and sets RobotGeometryRegistry.
  void configure_robot_geometry();

  // Checks the parameters of this node; reports every invalid one.
  bool check_system_parameters();

  // A step cannot run more often than its chain: reports every rate that would.
  bool check_step_rates();

  // Nor can the heartbeat, which comes from the real-time chain. Once configured.
  bool check_heartbeat_rate();

  // The step of the supervision cycles of this node.
  void supervise(crom::Cycle & cycle);

  // What runs, each in a thread CROM makes (D-87, D-161): two chains, whose steps run in a
  // fixed order, the real-time one at rt_freq and the slow one at slow_freq (the plugins
  // whose work takes long); and, at freq, the activities whose work needs no order: the
  // supervision and the goals of this node, and the reading of the sensors.
  void add_rt_steps(crom::Activity & rt);
  void add_slow_steps(crom::Activity & slow);
  void add_activities(std::optional<std::uint64_t> max_cycles);

  // The steps of this node, each a method (D-157). In the real-time chain: safety, the steps
  // of the sensors and the localizer (which raise perceptions and pose), and the heartbeat.
  // As activities: the supervision and the goals. In the slow chain: the watch of the goals
  // and the navigation state as text, for whoever reads it.
  void check_safety_rt(crom::Cycle & cycle);
  void sense_rt(crom::Cycle & cycle);
  void locate_rt(crom::Cycle & cycle);
  void beat_rt(crom::Cycle & cycle);
  void follow_goals(crom::Cycle & cycle);
  void watch_goals(crom::Cycle & cycle);
  void tell_nav_state(crom::Cycle & cycle);

  // What new data raises in the chains, made again with them for each run: perceptions and
  // pose in the real-time chain, new goals in the slow one; and new data on the inputs of the
  // sensors (CROM D-156, D-162), which wakes the real-time chain for them.
  crom::TopicTrigger sensor_data_;
  crom::Trigger perceptions_;
  crom::Trigger pose_;
  crom::Trigger goals_;

  // The navigation state: one for the whole of EasyNav, given to every node. It outlives a
  // reconfiguration, so the last pose, the mission and the maps do too.
  NavState state_;
  // The views of this node: of its goals activity and its safety step (real-time chain), and
  // of the two steps it has in the slow chain, which watch the goals and tell the state as
  // text.
  NodeNavState nav_state_ {"system_node"};
  NavState watched_ {state_.view("system_node")};
  NavState told_ {state_.view("system_node")};
  // The safety diagnostics on "diagnostics": said by the safety step, and when the run
  // ends. Between the first configure and the end.
  std::optional<Diagnostics> diagnostics_;

  std::unique_ptr<ControllerNode> controller_node_;
  std::unique_ptr<LocalizerNode> localizer_node_;
  std::unique_ptr<MapsManagerNode> maps_manager_node_;
  std::unique_ptr<PlannerNode> planner_node_;
  std::unique_ptr<SensorsNode> sensors_node_;
  std::unique_ptr<RecoveryManagerNode> recovery_node_;

  // Kept across cleanup and configure: the mission is not lost.
  std::unique_ptr<GoalManager> goal_manager_;

  // How many times the goals had been set when the slow chain last looked: a change makes
  // the planner plan at once.
  std::uint64_t goals_seen_ {0};
  // The keys_version() of the navigation state supervise() last looked at.
  std::uint64_t keys_seen_ {0};
  crom::Out<crom::std_msgs::msg::String> nav_state_out_;
  // What the recovery system asks things of: this node, for as long as it lives.
  std::shared_ptr<SystemActions> actions_;

  double rt_freq_ {200.0};
  double freq_ {200.0};
  double slow_freq_ {10.0};
  double nav_state_freq_ {5.0};

  // Set by request_shutdown(): the run ends, and the reason is told.
  std::atomic<bool> shutdown_requested_ {false};
  std::string shutdown_reason_;
  mutable std::mutex shutdown_reason_mutex_;

  // A mission abort asked by the recovery system, from its chain (slow or real time), to the
  // goals activity, which applies it in its own steps: the mission is only touched from
  // there. A mailbox of CROM: sending never waits, not even in real time, and nothing is
  // lost in silence (D-87).
  // Made again for each run (make_abort_mailbox()): its receiver is of the activity it was
  // given to. Its ends go before it (members are destroyed in reverse order).
  struct Aborts
  {
    explicit Aborts(std::size_t capacity)
    : mailbox("aborts", capacity), sender(mailbox.sender()), receiver(mailbox.receiver()) {}
    crom::Mailbox<crom::std_msgs::msg::String> mailbox;
    crom::MailboxSender<crom::std_msgs::msg::String> sender;
    crom::MailboxReceiver<crom::std_msgs::msg::String> receiver;
  };
  std::unique_ptr<Aborts> aborts_;
  void make_abort_mailbox();

  // In the goals stage: the abort asked meanwhile, if any.
  void apply_abort_request();

  // ---- Reconfiguration asked by the recovery system.
  struct ReconfigureRequest
  {
    std::vector<ParameterChange> changes;
    bool restore {false};
    std::string reason;
  };
  // One run of its activities and chains, from active to whatever ends it.
  void run_once(
    std::optional<std::uint64_t> max_cycles, bool realtime, Result & result,
    std::string & failure);
  // With no cycle running: applies the request, or leaves everything as it was.
  // Whether EasyNav is active again.
  bool apply_reconfigure(ReconfigureRequest request);
  // From wherever it is to unconfigured, the parameters, and up to active again.
  bool restart_with(const std::vector<ParameterChange> & changes);
  // The component of a node of EasyNav by its name, or nullptr.
  crom::Component * find_node(const std::string & name);
  // Sets a parameter; what it was before. Throws if the node refuses the value.
  static crom::ParamSetting set_parameter(
    crom::Component & node,
    const crom::ParamSetting & setting);

  // Written by the stage of the recovery system (the slow chain) and read by that same
  // stage, which ends the run; then by run(), once no chain runs. No two threads at once.
  std::optional<ReconfigureRequest> pending_reconfigure_;

  // Leaves a reconfiguration to be applied between cycles, without ending the chains.
  void ask_reconfigure(ReconfigureRequest request);
  // Between cycles: applies the pending one if EasyNav is active; if not, it waits until it is.
  void apply_pending_reconfigure();
  // Whether every node and parameter of `changes` exists; says which does not.
  bool are_known(const std::vector<ParameterChange> & changes, const std::string & reason);

  // What a chain cannot change while it runs, and its values in the run in progress.
  using FixedParameters = std::map<std::string, crom::ParamValue>;
  FixedParameters fixed_parameters();
  bool check_fixed_parameters();
  std::optional<FixedParameters> fixed_while_running_;
  // What each parameter was before its first change: "node/parameter" -> its value then.
  std::map<std::string, ParameterChange> original_parameters_;
};

}  // namespace easynav

#endif  // EASYNAV_SYSTEM__SYSTEMNODE_HPP_
