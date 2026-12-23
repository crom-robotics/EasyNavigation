# Copyright 2025 Intelligent Robotics Lab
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
What each topic of EasyNav is and how a person reads it.

Nothing here knows who brings the messages: the verbs of `ros2 easynav` get them from ROS 2
(see ros_controllers) and the TUI from CROM. A processor says its TOPIC and its TYPE, and
makes text of a message, which has the same fields from both.
"""

import math
import time

from rich.markup import escape


class TwistProcessor():

    TOPIC = 'cmd_vel'
    TYPE = 'geometry_msgs/msg/Twist'

    @staticmethod
    def msg2text(msg) -> str:
        return (
            'Twist:\n'
            f'  linear : x={msg.linear.x:.3f}, y={msg.linear.y:.3f}, z={msg.linear.z:.3f}\n'
            f'  angular: x={msg.angular.x:.3f}, y={msg.angular.y:.3f}, z={msg.angular.z:.3f}'
        )


class TwistStampedProcessor():

    TOPIC = 'cmd_vel_stamped'
    TYPE = 'geometry_msgs/msg/TwistStamped'

    @staticmethod
    def msg2text(msg) -> str:
        tw = msg.twist
        return (
            'TwistStamped:\n'
            f'  linear : x={tw.linear.x:.3f}, y={tw.linear.y:.3f}, z={tw.linear.z:.3f}\n'
            f'  angular: x={tw.angular.x:.3f}, y={tw.angular.y:.3f}, z={tw.angular.z:.3f}'
        )


# Mapping of NavigationControl.type (uint8) to (label, color)
NC_TYPE_MAP: dict[int, tuple[str, str]] = {
    0: ('REQUEST',   'green'),
    1: ('REJECT',    'red'),
    2: ('ACCEPT',    'green'),
    3: ('FEEDBACK',  'green'),
    4: ('FINISHED',  'green'),
    5: ('FAILED',    'red'),
    6: ('CANCEL',    'yellow'),
    7: ('CANCELLED', 'yellow'),
    8: ('ERROR',     'red'),
    9: ('PAUSE',     'yellow'),
    10: ('RESUME',   'green'),
    11: ('PAUSED',   'yellow'),
    12: ('RESUMED',  'green'),
}


# ---------- Formatting helpers ----------

def _fmt_duration(dur) -> str:
    try:
        sec = dur.sec
        nsec = dur.nanosec
        return f'{sec + nsec/1e9:.3f}s'
    except Exception:
        return str(dur)


def _fmt_pose(pose) -> str:
    try:
        p = pose.pose if hasattr(pose, 'pose') else pose
        px, py, pz = p.position.x, p.position.y, p.position.z
        ox, oy, oz, ow = p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
        return (
            f'pos=({px:.3f}, {py:.3f}, {pz:.3f}), '
            f'quat=({ox:.3f}, {oy:.3f}, {oz:.3f}, {ow:.3f})'
        )
    except Exception:
        return str(pose)


class EasyNavControlProcessor():

    TOPIC = 'easynav_control'
    TYPE = 'easynav_interfaces/msg/NavigationControl'

    @staticmethod
    def msg2text(msg) -> str:
        t_val: int = msg.type
        label, color = NC_TYPE_MAP.get(t_val, (str(t_val), 'white'))
        type_line = f'[{color}]{label}[/{color}]'

        pose_txt = _fmt_pose(msg.current_pose) if msg.current_pose else '—'
        nav_time_txt = _fmt_duration(msg.navigation_time) if msg.navigation_time else '—'
        eta_txt = _fmt_duration(
            msg.estimated_time_remaining) if msg.estimated_time_remaining else '—'
        dist_cov_txt = f'{msg.distance_covered:.3f} m'if isinstance(
            msg.distance_covered, (int, float)) else '—'
        dist_goal_txt = f'{msg.distance_to_goal:.3f} m' if isinstance(
            msg.distance_to_goal, (int, float)) else '—'

        text = (
            f'Type: {type_line}\n'
            f'Message: {escape(msg.status_message)}\n'
            f'Current pose: {pose_txt}\n'
            f'Navigation time: {nav_time_txt}\n'
            f'ETA: {eta_txt}\n'
            f'Distance covered: {dist_cov_txt}\n'
            f'Distance to goal: {dist_goal_txt}'
        )
        return text


# Mapping for GoalManagerInfo.status (uint8)
GM_STATUS_MAP: dict[int, tuple[str, str]] = {
    0: ('IDLE',   'yellow'),
    1: ('ACTIVE', 'green'),
}


def _quat_to_yaw(q) -> float:
    x, y, z, w = q.x, q.y, q.z, q.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class GoalManagerInfoProcessor():

    TOPIC = 'easynav_manager_info'
    TYPE = 'easynav_interfaces/msg/GoalManagerInfo'

    @staticmethod
    def msg2text(msg) -> str:

        s_val: int = msg.status
        s_label, s_color = GM_STATUS_MAP.get(s_val, (str(s_val), 'white'))
        status_line = f'Status: [{s_color}]{s_label}[/{s_color}]'

        pos_ok = (msg.position_distance <= msg.position_tolerance)
        ang_ok = (abs(msg.angle_distance) <= msg.angle_tolerance)

        if pos_ok:
            pos_line = (
                f'[green]Position: distance={msg.position_distance:.3f} m '
                f'/ tol={msg.position_tolerance:.3f} m[/green]'
            )
        else:
            pos_line = (
                f'Position: distance={msg.position_distance:.3f} m '
                f'/ tol={msg.position_tolerance:.3f} m'
            )

        if pos_ok and ang_ok:
            ang_line = (
                f'[green]Angle: distance={msg.angle_distance:.3f} rad '
                f'/ tol={msg.angle_tolerance:.3f} rad[/green]'
            )
        else:
            ang_line = (
                f'Angle: distance={msg.angle_distance:.3f} rad '
                f'/ tol={msg.angle_tolerance:.3f} rad'
            )

        goals_count = len(msg.goals.goals)
        goals_line = f'Goals remaining: {goals_count}'

        if goals_count > 0:
            g0 = msg.goals.goals[0]
            pose0 = g0.pose if hasattr(g0, 'pose') else g0
            x = pose0.position.x
            y = pose0.position.y
            z = pose0.position.z
            yaw = _quat_to_yaw(pose0.orientation)
            first_goal_line = f'First goal: x={x:.3f}, y={y:.3f}, z={z:.3f}, yaw={yaw:.3f} rad'
        else:
            first_goal_line = 'First goal: —'

        return '\n'.join([status_line, pos_line, ang_line, goals_line, first_goal_line])


class NavStateProcessor():
    """
    Show the navigation state of EasyNav: the text of 'easynav_navstate'.

    EasyNav writes there every key of its NavState and its value, one per line and sorted
    by key, only while somebody reads it.
    """

    TOPIC = 'easynav_navstate'
    TYPE = 'std_msgs/msg/String'

    WAITING = 'Waiting for "easynav_navstate"…'
    EMPTY = 'NavState is empty'

    @staticmethod
    def msg2text(msg) -> str:
        return msg.data

    @classmethod
    def render(cls, text: str | None) -> str:
        """Give what a person reads: the text as it is, or why there is none."""
        if text is None:
            return cls.WAITING
        if not text.strip():
            return cls.EMPTY
        return text.rstrip('\n')


# Mapping of DiagnosticStatus.level (uint8) to (label, color)
DIAG_LEVEL_MAP: dict[int, tuple[str, str]] = {
    0: ('OK', 'green'),
    1: ('WARN', 'yellow'),
    2: ('ERROR', 'red'),
    3: ('STALE', 'red'),
}


def _level_of(status) -> int:
    # A 'byte' is a number in CROM and bytes in rclpy.
    level = status.level
    return level if isinstance(level, int) else int.from_bytes(level, 'little')


class DiagnosticsProcessor():
    """
    Show every diagnostic of EasyNav: the last status of each name, whoever wrote it.

    'diagnostics' has several writers (sensors, planner, localizer, recovery), each with
    the statuses it knows: a message never replaces what the others said.
    """

    TOPIC = 'diagnostics'
    TYPE = 'diagnostic_msgs/msg/DiagnosticArray'

    # A status nobody repeated for this long is shown as old (writers repeat theirs).
    OLD_AFTER = 5.0

    def __init__(self):
        # name -> (status, when it arrived, by time.monotonic())
        self.statuses: dict = {}

    def merge(self, msg, now: float | None = None) -> None:
        """Keep the statuses of `msg`, each in the place of the one with its name."""
        now = time.monotonic() if now is None else now
        for status in msg.status:
            self.statuses[status.name] = (status, now)

    def text(self, now: float | None = None) -> str:
        """Render every status known: the worst first, then by name."""
        return self.render(self.statuses, time.monotonic() if now is None else now)

    @staticmethod
    def status2text(status, age: float | None = None) -> str:
        level = _level_of(status)
        label, color = DIAG_LEVEL_MAP.get(level, (str(level), 'white'))
        hw = f' ({status.hardware_id})' if status.hardware_id else ''
        values = ''
        if status.values:
            values = ' {' + ', '.join(f'{v.key}={v.value}' for v in status.values) + '}'
        # Only the severity label is markup: ROS text may contain brackets.
        text = escape(f'[{status.name}]{hw}: {status.message}{values}')
        old = f' [dim](last said {age:.0f} s ago)[/dim]' if age is not None else ''
        return f'[{color}]{label}[/{color}] {text}{old}'

    @classmethod
    def render(cls, statuses: dict, now: float | None = None) -> str:
        if not statuses:
            return 'No diagnostics yet…'

        lines = []
        for name in sorted(statuses, key=lambda n: (-_level_of(statuses[n][0]), n)):
            status, when = statuses[name]
            age = None if now is None else now - when
            lines.append(cls.status2text(
                status, age if age is not None and age > cls.OLD_AFTER else None))
        return '\n'.join(lines)

    @classmethod
    def msg2text(cls, msg) -> str:
        """Render the statuses of one message alone."""
        if not msg.status:
            return 'No diagnostics yet…'
        return '\n'.join(cls.status2text(status) for status in msg.status)


# Mapping of rcl_interfaces/Log.level (uint8) to (label, color) -- same severity numbering
# rosout itself uses.
LOG_DEBUG = 10
LOG_LEVEL_MAP: dict[int, tuple[str, str]] = {
    LOG_DEBUG: ('DEBUG', 'white'),
    20: ('INFO', 'green'),
    30: ('WARN', 'yellow'),
    40: ('ERROR', 'red'),
    50: ('FATAL', 'red'),
}


class MitigationProcessor():
    """
    Show what the recovery system does: the log of 'mitigation' (rcl_interfaces/msg/Log).

    Carries what RecoveryMitigationBase::report() logs while a mitigation is active, plus
    DiagnosticRecoveryManager's "resolved" sentinel (level DEBUG, see is_resolved_sentinel) once
    the diagnostic that triggered it clears.
    """

    TOPIC = 'mitigation'
    TYPE = 'rcl_interfaces/msg/Log'

    @staticmethod
    def is_resolved_sentinel(msg) -> bool:
        """Check whether msg is the "clear your log" marker, not a report."""
        return msg.level == LOG_DEBUG

    @staticmethod
    def msg2line(msg) -> str:
        """Render one Log entry as a single colored line for the Mitigation panel."""
        label, color = LOG_LEVEL_MAP.get(msg.level, (str(msg.level), 'white'))
        return f'[{color}]{label}[/{color}] ' + escape(f'[{msg.name}]: {msg.msg}')
