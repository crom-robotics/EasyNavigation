# EasyNav deployed to a robot with `crom deploy`

This directory is a workspace to deploy EasyNav on CROM to a robot. Here the robot is the
fake one of CROM (a container with systemd and sshd, on the network of this computer), and
the Kobuki it drives is simulated by Gazebo on this computer: the whole way to a real robot,
with no robot.

```
./setup.sh <CROM> <EasyNavigation> <easynav_plugins> <easynav_playgrounds>   # once
./try.sh <setup.bash of the workspace with the Kobuki simulation>
```

`setup.sh` links the checkouts into `src/` (CROM, EasyNavigation and easynav_plugins on
their `crom` branch, and the package of the Kobuki worlds, for the map) and locks the
environment. `try.sh` then:

1. starts the fake robot (`tools/fake_robot/start.sh` of CROM, sshd on port 2223),
2. starts the simulated Kobuki here (Gazebo without a window, ROS 2 domain 52, Zenoh),
3. runs `crom deploy`: the environment of `pixi.lock` is packed and sent, the workspace is
   built on the robot, and EasyNav starts there as a service; it is up when
   `/system_node` is Active,
4. sends a goal (3, 1 by default) and follows the Kobuki until it arrives,
5. stops everything it started.

What it said, on a fresh robot:

```
fake robot easynav-fake-robot: ssh -p 2223 crom@localhost
deploying kobuki_nav to fakebot (crom@localhost:2223)
  [1/7] checking the machine ... ready (0.2 s)
  [2/7] packing environment 'robot' for linux-64 ... packed 1459 MiB (13.4 s)
  [3/7] sending the environment ... sent and unpacked (22.2 s)
  [4/7] sending the sources ... sent (0.4 s)
  [5/7] building release 1 on the machine ... built (38.2 s)
  [6/7] writing the release ... release 1 is ready (0.2 s)
  [7/7] starting release 1 ... up: /system_node is Active and every process ran for 5 s (7.0 s)
release 1 of kobuki_nav is on fakebot
RESULT arrived=True final_odom=(3.116, 1.006) final_filtered=(3.026, 1.040) distance=0.12 cmds=983 max_v=1.00
EasyNav on the fake robot: the Kobuki reached the goal
```

The clock of the robot follows the `/clock` of the simulator by itself (`clock: auto`).
While it runs, `crom deploy status`, `crom deploy logs easynav -f`, and on the robot
`~/crom/current/bin/run crom graph` show what goes on.

## To a real robot

`crom.system.yaml` says what runs where. For a robot of your own:

- `ssh:` and `platform:` (`linux-aarch64` for a Raspberry Pi), and `clock: system`;
- the drivers of the base and the lidar as processes before `easynav` (with `after:`), and
  the parameters of your robot in place of the Kobuki's;
- `crom doctor` says what the robot needs before the first deploy.

`crom deploy init --robot kobuki|icreate3|turtlebot4` writes a first description for those
robots. The `.cromignore` of `deploy/` keeps these workspaces out of the copy of
EasyNavigation that is sent to a robot.
