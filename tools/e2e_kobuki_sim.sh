#!/usr/bin/env bash
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# EasyNav on CROM drives the simulated Kobuki of the playground to a goal, end to end, all
# from one workspace (CROM, EasyNav and easynav_playgrounds built in it):
#
#   tools/e2e_kobuki_sim.sh <workspace> [x y]
#
# Starts a Zenoh router of its own, Gazebo without a window, and EasyNav; sends the goal
# (3, 1 by default) and follows the Kobuki until it arrives; stops everything it started.
# Logs go to ~/.cache/easynav_e2e (E2E_WORK=<dir>: elsewhere). E2E_CROMD=<path> runs
# another cromd (to find which one broke something); E2E_ENV="VAR=value ..." adds variables (CROM_STATS_PERIOD=10: the
# counters of the gateway in its log). E2E_LATE_CLOCK=<seconds> starts the simulator that
# long after EasyNav: its time comes while the components already run. E2E_LOCKSTEP=1:
# cromd drives Gazebo in lockstep with the cycles (crom clock pin gazebo, D-62 (2)).
# E2E_SAFE=1: in safety mode (kobuki_safety.params.yaml, pinned as kobuki.system.yaml says),
# with a safety PLC that stops the robot, limits its speed and goes silent on the way
# (tools/plc.py), and at the end down and up by crom mode; the run is good if it did all that
# and arrived.
# E2E_LOAD=<n>: n processes that keep a processor busy each, for a slow machine.
# E2E_LIDAR3D=1: the Kobuki also carries the 3D lidar of the playground, which sees the top of
# the robot (kobuki_lidar3d.params.yaml): it arrives with it, its cloud reaches EasyNav and the
# robot is cropped from it.

set -u
WS=$(cd "${1:?the workspace}" && pwd)
GOAL_X=${2:-3.0}
GOAL_Y=${3:-1.0}
DOMAIN=${E2E_DOMAIN:-47}
PORT=${E2E_ZENOH_PORT:-7491}
HERE=$(cd "$(dirname "$0")" && pwd)
WORK="${E2E_WORK:-$HOME/.cache/easynav_e2e}"
mkdir -p "$WORK"
PARAMS="$HERE/../easynav_system/params/kobuki_costmap_mpc.params.yaml"

# Nothing of this domain may be running: it would mix with this run.
for p in $(pgrep -u "$USER" -f 'gz sim|system_main|rmw_zenohd|cromd' 2>/dev/null); do
  if tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$DOMAIN"; then
    echo "a process of domain $DOMAIN is running ($p): stop it first" >&2
    exit 2
  fi
done

ENV="source /opt/ros/rolling/setup.bash && source $WS/install/setup.bash && \
export ROS_DOMAIN_ID=$DOMAIN GZ_PARTITION=easynav_e2e_$DOMAIN RMW_IMPLEMENTATION=rmw_zenoh_cpp \
ZENOH_CONFIG_OVERRIDE='connect/endpoints=[\"tcp/127.0.0.1:$PORT\"];scouting/multicast/enabled=false' \
CROM_ZENOH_ROUTER=tcp/127.0.0.1:$PORT CROM_SECURITY_DIR=$WORK/no-security\
${E2E_CROMD:+ CROM_CROMD=$E2E_CROMD}${E2E_ENV:+ $E2E_ENV} && unset ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI"
# The security of the user (crom security enable) is not that of this test: off.

PGIDS=()
start() {  # name, command
  setsid env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin bash -c "$2" > "$WORK/$1.log" 2>&1 &
  # Its own group is its pid (setsid does not fork here). Not read with ps: read before the
  # child calls setsid, it is the group of this script, which cleanup would then kill.
  PGIDS+=("$!")
}
OWN_GROUP=$(ps -o pgid= -p $$ | tr -d ' ')
cleanup() {
  # What the daemon of the domain said, kept with the rest of the logs.
  cp "/dev/shm/crom-$(id -u)-$DOMAIN/.cromd.log" "$WORK/cromd.log" 2>/dev/null
  for g in "${PGIDS[@]}"; do [ "$g" != "$OWN_GROUP" ] && kill -INT -- -"$g" 2>/dev/null; done
  sleep 3
  for g in "${PGIDS[@]}"; do [ "$g" != "$OWN_GROUP" ] && kill -KILL -- -"$g" 2>/dev/null; done
  # The daemon of the domain lives in a session of its own.
  local daemons=()
  for p in $(pgrep -u "$USER" -x cromd 2>/dev/null); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$DOMAIN" && daemons+=("$p")
  done
  [ ${#daemons[@]} -gt 0 ] && kill "${daemons[@]}" 2>/dev/null
  # Gone before this ends: the next run must not find them (it refuses to mix).
  for _ in $(seq 100); do
    local left=0
    for g in "${PGIDS[@]}"; do pgrep -g "$g" >/dev/null 2>&1 && left=1; done
    for p in "${daemons[@]}"; do kill -0 "$p" 2>/dev/null && left=1; done
    [ $left = 0 ] && return
    sleep 0.1
  done
  [ ${#daemons[@]} -gt 0 ] && kill -KILL "${daemons[@]}" 2>/dev/null
}
trap cleanup EXIT

start router "source /opt/ros/rolling/setup.bash && \
ZENOH_CONFIG_OVERRIDE='listen/endpoints=[\"tcp/127.0.0.1:$PORT\"];scouting/multicast/enabled=false' \
exec ros2 run rmw_zenoh_cpp rmw_zenohd"
sleep 2
start_gazebo() {
  start gazebo "$ENV && exec ros2 launch easynav_playground_kobuki_worlds gazebo_sim.launch.yaml gui:=false${E2E_LIDAR3D:+ lidar3d:=true}"
  for i in $(seq 1 90); do
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 10 ros2 topic list --no-daemon" \
      2>/dev/null | grep -qx /clock && break
    [ "$i" = 90 ] && { echo "Gazebo did not start: $WORK/gazebo.log" >&2; exit 1; }
    sleep 1
  done
  echo "Gazebo is up"
}
# A busy machine: each one takes a processor, for as long as the run lasts.
for i in $(seq 1 "${E2E_LOAD:-0}"); do start "load$i" "while :; do :; done"; done
# With E2E_LATE_CLOCK=<seconds>, EasyNav first and the simulator that much later: the time
# of the domain changes to the simulator's once the components run (D-101).
if [ -z "${E2E_LATE_CLOCK:-}" ]; then start_gazebo; fi

SAFE=()
PIN=()
if [ -n "${E2E_LIDAR3D:-}" ]; then
  SAFE=(--params-file "$HERE/../easynav_system/params/kobuki_lidar3d.params.yaml")
fi
if [ -n "${E2E_SAFE:-}" ]; then
  start plc "$ENV && exec python3 $HERE/plc.py"
  # The system file of the Kobuki, with the parameters files of this run.
  SYSTEM="$WORK/kobuki.system.yaml"
  sed "s|--params-file \([^ ]*\)|--params-file $HERE/../easynav_system/params/\1|g" \
    "$HERE/../easynav_system/params/kobuki.system.yaml" > "$SYSTEM"
  SAFE+=(--params-file "$HERE/../easynav_system/params/kobuki_safety.params.yaml"
    -p system_node:safety.system_file:=$SYSTEM)
  # As deployed: on the processors the system file gives EasyNav (E2E_PIN=<cpus>: others).
  CPUS=${E2E_PIN:-$(sed -n 's/^ *cpus: *\[\(.*\)\].*/\1/p' "$SYSTEM" | tr -d ' ')}
  [ -n "$CPUS" ] && PIN=(taskset -c "$CPUS")
fi
start easynav "$ENV && exec ${PIN[*]} ros2 run easynav_system system_main --ros-args --params-file $PARAMS ${SAFE[*]}"
# The daemon of the domain comes with EasyNav: then it is told to drive the world.
if [ -n "${E2E_LOCKSTEP:-}" ]; then
  for i in $(seq 1 60); do
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 10 crom clock pin gazebo default" \
      > /dev/null 2>&1 && break
    [ "$i" = 60 ] && { echo "no cromd to drive the world" >&2; exit 1; }
    sleep 1
  done
  echo "cromd drives the world"
  sleep 3
  env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 20 crom clock" > "$WORK/crom_clock_start.txt" 2>&1
fi
if [ -n "${E2E_LATE_CLOCK:-}" ]; then sleep "$E2E_LATE_CLOCK"; start_gazebo; fi
RESULT=$(env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin bash -c \
  "$ENV && timeout -s KILL 240 python3 $HERE/goal.py $GOAL_X $GOAL_Y 180" \
  2>&1 | tee "$WORK/goal.log" | tail -1)
echo "$RESULT"
if [ -n "${E2E_LIDAR3D:-}" ]; then
  # The cloud reaches CROM, and the robot is cropped from it (it never says it cannot).
  env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 15 crom topic hz /lidar3d/points --timeout 5" \
    > "$WORK/lidar3d_hz.txt" 2>&1
  LIDAR3D=ok
  grep -q "cannot be cropped" "$WORK/easynav.log" && LIDAR3D="the robot was not cropped"
  grep -qiE "[0-9.]+ *hz|rate" "$WORK/lidar3d_hz.txt" || LIDAR3D="no cloud: $WORK/lidar3d_hz.txt"
  echo "LIDAR3D $LIDAR3D"
fi
if [ -n "${E2E_SAFE:-}" ]; then
  # Its last phase may outlast the arrival.
  for i in $(seq 1 20); do grep -q "^PLC RESULT" "$WORK/plc.log" && break; sleep 1; done
  grep "^PLC" "$WORK/plc.log" || echo "PLC RESULT it said nothing"
fi
env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 20 crom ps" > "$WORK/crom_ps.txt" 2>&1
if [ -n "${E2E_SAFE:-}" ]; then
  # The modes of the system: EasyNav goes down and comes back up when asked.
  MODES=ok; : > "$WORK/modes.txt"
  for step in "load $SYSTEM" "set safe_stop --because e2e" "set nominal --because e2e"; do
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 60 crom mode $step" \
      >> "$WORK/modes.txt" 2>&1 || { MODES="failed: crom mode $step"; break; }
  done
  echo "MODES $MODES"
  # Again after the transitions: how long they held what they share.
  env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 20 crom ps" > "$WORK/crom_ps_after_modes.txt" 2>&1
fi
env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 20 crom clock" > "$WORK/crom_clock.txt" 2>&1
# What CROM knows of the topics the robot depends on: a run that does not move says why.
for topic in /scan_raw ${E2E_LIDAR3D:+/lidar3d/points} /odom /clock /cmd_vel /localizer_node/costmap/pose /easynav_navstate; do
  env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ENV && timeout -s KILL 20 crom topic info $topic"
done > "$WORK/topics.txt" 2>&1
# Who is linked to whom over loopback: a Zenoh peer link that never formed shows here.
{ ps -u "$USER" -o pid=,args= | grep -E 'cromd|rmw_zenohd|bridge|system_main|gz sim' | grep -v grep
  echo; ss -tlnp 2>/dev/null | grep -E '127\.0\.0\.1|\[::1\]'
  echo; ss -tnp state established 2>/dev/null | grep -E '127\.0\.0\.1|\[::1\]'; } > "$WORK/links.txt" 2>&1
# A run that did not arrive, asked before anything stops: does the simulator publish for a
# subscriber that arrives now (ROS 2 alone)? does CROM get it? and once cromd declares its
# subscriptions again (restarted)?
diagnose() {
  local in_env="env -i HOME=$HOME USER=$USER PATH=/usr/bin:/bin bash -c"
  { echo "== ROS 2 alone, a new subscriber of /scan_raw"
    $in_env "$ENV && timeout -s KILL 10 ros2 topic echo --once --no-daemon /scan_raw --field header" 2>&1 | head -5
    echo "== CROM, /scan_raw"
    $in_env "$ENV && timeout -s KILL 10 crom topic hz /scan_raw --timeout 5" 2>&1 | tail -2
    # A robot that stops short: does the controller still command (CROM), does it reach
    # ROS 2 (the gateway), and what does the navigation say of itself?
    echo "== CROM, /cmd_vel"
    $in_env "$ENV && timeout -s KILL 10 crom topic hz /cmd_vel --timeout 5" 2>&1 | tail -2
    echo "== ROS 2, /cmd_vel"
    $in_env "$ENV && timeout -s KILL 10 ros2 topic echo --once --no-daemon /cmd_vel" 2>&1 | head -8
    echo "== CROM, the navigation state"
    $in_env "$ENV && timeout -s KILL 10 crom topic echo /easynav_navstate --once" 2>&1 | head -60
    echo "== crom daemon restart"
    $in_env "$ENV && timeout -s KILL 40 crom daemon restart" 2>&1
    sleep 3
    echo "== CROM, /scan_raw, after"
    $in_env "$ENV && timeout -s KILL 10 crom topic hz /scan_raw --timeout 5" 2>&1 | tail -2
    $in_env "$ENV && timeout -s KILL 20 crom topic info /scan_raw" 2>&1
  } > "$WORK/diagnosis.txt" 2>&1
}
if [ -n "${E2E_SAFE:-}" ] && [ "$MODES" != ok ]; then
  echo "EasyNav on CROM: the modes of the system failed (logs in $WORK)"; exit 1
fi
if [ -n "${E2E_SAFE:-}" ] && ! grep -q "^PLC RESULT ok" "$WORK/plc.log"; then
  echo "EasyNav on CROM: the safety channel was not obeyed (logs in $WORK)"; exit 1
fi
if [ -n "${E2E_LIDAR3D:-}" ] && [ "$LIDAR3D" != ok ]; then
  echo "EasyNav on CROM: the 3D lidar was not used as it should ($LIDAR3D, logs in $WORK)"; exit 1
fi
case "$RESULT" in
  *"arrived=True"*) echo "EasyNav on CROM: the Kobuki reached the goal"; exit 0 ;;
  *) FAIL="$WORK.fail.$(date +%Y%m%d-%H%M%S)"
     diagnose
     cleanup; trap - EXIT; cp -r "$WORK" "$FAIL"
     echo "EasyNav on CROM: the goal was not reached (logs in $FAIL)"; exit 1 ;;
esac
