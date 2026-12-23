#!/usr/bin/env python3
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

"""
A safety PLC that is not there, for the end-to-end test in safety mode (E2E_SAFE=1).

It tells its state twenty times per second and, once the robot moves, goes through what a
real one does: a protective stop, a safely limited speed, and silence. It looks at the
odometry of the simulator, not at what EasyNav says, and ends with a line per phase.
"""

import math
import sys
import time

from easynav_interfaces.msg import SafetyStatus

from nav_msgs.msg import Odometry

import rclpy

SLOW = 0.2  # m/s
# Name, seconds, what the channel says; None: nothing at all.
PHASES = [
    ('stop', 3.0, {'protective_stop': True}),
    ('released', 2.0, {}),
    ('slow', 3.0, {'speed_limited': True, 'max_linear_vel': SLOW, 'max_angular_vel': 1.0}),
    ('free', 2.0, {}),
    ('silent', 3.0, None),
    ('back', 2.0, {}),
]
# How long the robot may take to do what a phase asks (s): braking, and the timeout (0.5 s).
SETTLE = 1.6


def main():
    rclpy.init()
    node = rclpy.create_node('safety_plc')
    speeds = []

    def on_odom(message):
        twist = message.twist.twist
        speeds.append((time.monotonic(), math.hypot(twist.linear.x, twist.linear.y),
                       abs(twist.angular.z)))

    node.create_subscription(Odometry, '/odom', on_odom, 10)
    out = node.create_publisher(SafetyStatus, '/easynav_safety_status', 1)

    def tell(seconds, says):
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            if says is not None:
                status = SafetyStatus(**says)
                status.header.stamp = node.get_clock().now().to_msg()
                out.publish(status)
            until = time.monotonic() + 0.05
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.005)
        return [s for s in speeds if s[0] >= start]

    # Nothing to restrict until the robot is on its way.
    while not speeds or speeds[-1][1] < 0.3:
        tell(0.1, {})
    failed = []
    for name, seconds, says in PHASES:
        seen = tell(seconds, says)
        late = [s for s in seen if s[0] >= seen[0][0] + min(SETTLE, seconds)] or seen[-1:]
        fastest, turning = max(s[1] for s in late), max(s[2] for s in late)
        stopped_after = next((s[0] - seen[0][0] for s in seen if s[1] < 0.01), None)
        if name in ('stop', 'silent'):
            good = fastest < 0.01 and turning < 0.02
        elif name == 'slow':
            good = fastest < SLOW + 0.02
        else:
            good = True  # Whether it goes on is told by its arrival.
        failed += [] if good else [name]
        print(f'PLC {name}: fastest {fastest:.3f} m/s, stopped after '
              f'{"-" if stopped_after is None else f"{stopped_after:.2f} s"} '
              f'{"ok" if good else "WRONG"}', flush=True)
    print(f'PLC RESULT {"wrong: " + ", ".join(failed) if failed else "ok"}', flush=True)
    while rclpy.ok():  # All well until the end of the run.
        tell(1.0, {})


try:
    main()
except KeyboardInterrupt:
    sys.exit(0)
