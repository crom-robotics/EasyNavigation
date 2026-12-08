#!/bin/bash
# EasyNav deployed with crom deploy to CROM's fake robot, next to a Kobuki simulated here:
# the robot starts, Gazebo starts, EasyNav is built and started there, a goal is sent, and
# the Kobuki must reach it. Everything it started is stopped at the end.
# usage: try.sh <setup.bash of a ROS 2 workspace with the Kobuki simulation> [goal x] [goal y]
# Needs: crom (CROM installed and sourced), pixi, pixi-pack, podman, rsync, ssh; ./setup.sh first.
set -u
SIM_SETUP=$(cd "$(dirname "${1:?the setup.bash of the Kobuki simulation}")" && pwd)/$(basename "$1")
GOAL_X=${2:-3.0}; GOAL_Y=${3:-1.0}
HERE=$(cd "$(dirname "$0")" && pwd)
DOMAIN=52; PORT=2223; ROBOT=easynav-fake-robot
# On disk: /tmp is memory on many machines.
WORK=${TRY_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/easynav-deploy-try}
mkdir -p "$WORK"
[ -d "$HERE/src/CROM" ] || { echo "run ./setup.sh first" >&2; exit 2; }
command -v crom >/dev/null || { echo "crom is not on PATH: source the CROM install" >&2; exit 2; }

# Nothing of an earlier run may be left: another simulator would be another robot.
for p in $(pgrep -u "$(id -u)"); do
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$DOMAIN" && { echo "a process of domain $DOMAIN is running ($p): stop it first" >&2; exit 2; }
done 2>/dev/null
pgrep -x rmw_zenohd >/dev/null || { echo "no Zenoh router: ros2 run rmw_zenoh_cpp rmw_zenohd" >&2; exit 2; }

SIM_PGID=""
cleanup() {
  [ -n "$SIM_PGID" ] && { kill -INT -- -"$SIM_PGID" 2>/dev/null; sleep 5; kill -KILL -- -"$SIM_PGID" 2>/dev/null; }
  podman rm -f "$ROBOT" >/dev/null 2>&1
}
trap cleanup EXIT

[ -f "$WORK/key" ] || ssh-keygen -q -t ed25519 -N '' -f "$WORK/key"
rm -f "$WORK/known_hosts"
timeout -s KILL 600 "$HERE/src/CROM/tools/fake_robot/start.sh" "$WORK/key.pub" "$PORT" "$ROBOT" host || exit 1
export CROM_SSH_OPTIONS="-i $WORK/key -o UserKnownHostsFile=$WORK/known_hosts"

ROS="source $SIM_SETUP && export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_zenoh_cpp"
setsid env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ROS && exec ros2 launch easynav_playground_kobuki_worlds gazebo_sim.launch.yaml gui:=false" > "$WORK/gazebo.log" 2>&1 &
SIM_PGID=$(ps -o pgid= -p $! | tr -d ' ')
for i in $(seq 1 60); do
  env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ROS && timeout -s KILL 10 ros2 topic list --no-daemon" 2>/dev/null | grep -qx /clock && break
  sleep 1
done

cd "$HERE"
timeout -s KILL 3600 crom deploy || exit 1
RESULT=$(env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "$ROS && timeout -s KILL 120 python3 $HERE/goal.py $GOAL_X $GOAL_Y 60" 2>&1 | tail -1)
echo "$RESULT"
case "$RESULT" in
  *"arrived=True"*) echo "EasyNav on the fake robot: the Kobuki reached the goal"; exit 0 ;;
  *) echo "EasyNav on the fake robot: the goal was not reached (crom deploy logs, crom deploy status)"; exit 1 ;;
esac
