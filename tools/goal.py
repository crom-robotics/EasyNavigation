"""Sends one goal to EasyNav on CROM and follows the Kobuki until it arrives or time is up."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry

GOAL = (float(sys.argv[1]), float(sys.argv[2]))
BUDGET = float(sys.argv[3])
POSE_TOPIC = sys.argv[4] if len(sys.argv) > 4 else '/localizer_node/costmap/pose'


def main():
    rclpy.init()
    node = rclpy.create_node('e2e_monitor')
    seen = {'odom': None, 'filtered': None, 'cmd': 0, 'max_v': 0.0}

    def on_odom(m):
        seen['odom'] = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_filtered(m):
        seen['filtered'] = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_cmd(m):
        seen['cmd'] += 1
        seen['max_v'] = max(seen['max_v'], abs(m.linear.x))

    node.create_subscription(Odometry, '/odom', on_odom, 10)
    # Where EasyNav says the robot is: the pose of its localizer plugin, for people.
    node.create_subscription(PoseWithCovarianceStamped, POSE_TOPIC, on_filtered, 10)
    node.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    goal_pub = node.create_publisher(PoseStamped, '/goal_pose', 10)

    start = time.monotonic()
    sent_at = None
    last_print = 0.0
    arrived_at = None
    while time.monotonic() - start < BUDGET:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic() - start
        if sent_at is None and seen['filtered'] is not None and seen['odom'] is not None:
            # A few times: discovery through the gateway may take a moment.
            for _ in range(3):
                goal = PoseStamped()
                goal.header.frame_id = 'map'
                goal.header.stamp = node.get_clock().now().to_msg()
                goal.pose.position.x, goal.pose.position.y = GOAL
                goal.pose.orientation.w = 1.0
                goal_pub.publish(goal)
                rclpy.spin_once(node, timeout_sec=0.3)
            sent_at = now
            print(f'[{now:6.1f}] goal {GOAL} sent; pose {seen["filtered"]}, odom {seen["odom"]}', flush=True)
        if now - last_print > 2.0:
            last_print = now
            print(f'[{now:6.1f}] odom {seen["odom"]} filtered {seen["filtered"]} cmds {seen["cmd"]} '
                  f'max_v {seen["max_v"]:.2f}', flush=True)
        # The goal is in the map: judged with the pose EasyNav localizes, not with the
        # odometry, which is in its own frame and drifts.
        if sent_at is not None and seen['filtered'] is not None:
            d = math.dist(seen['filtered'], GOAL)
            if d < 0.25 and arrived_at is None:
                arrived_at = now
                print(f'[{now:6.1f}] ARRIVED: pose {seen["filtered"]} at {d:.2f} m of the goal, '
                      f'{now - sent_at:.1f} s after the goal', flush=True)
            if arrived_at is not None and now - arrived_at > 3.0:
                break
    final = seen['odom']
    d = math.dist(seen['filtered'], GOAL) if seen['filtered'] else float('nan')
    print(f'RESULT arrived={arrived_at is not None} final_odom={final} '
          f'final_filtered={seen["filtered"]} distance={d:.2f} cmds={seen["cmd"]} '
          f'max_v={seen["max_v"]:.2f}', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if arrived_at is not None else 1


sys.exit(main())
