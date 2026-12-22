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

import json
import math
import os
import shutil
import subprocess
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

from easynav_interfaces.msg import GoalManagerInfo, NavigationControl
from geometry_msgs.msg import Twist, TwistStamped

from rcl_interfaces.msg import Log

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from rich.markup import escape

from std_msgs.msg import String


class TwistProcessor():

    def __init__(self, node, callback):
        self.twist_sub = node.create_subscription(
            Twist,
            'cmd_vel',
            callback,
            10)

        self.twist_sub

    @staticmethod
    def msg2text(msg: Twist) -> str:
        return (
            'Twist:\n'
            f'  linear : x={msg.linear.x:.3f}, y={msg.linear.y:.3f}, z={msg.linear.z:.3f}\n'
            f'  angular: x={msg.angular.x:.3f}, y={msg.angular.y:.3f}, z={msg.angular.z:.3f}'
        )


class TwistStampedProcessor():

    def __init__(self, node, callback):
        self.twist_sub = node.create_subscription(
            TwistStamped,
            'cmd_vel_stamped',
            callback,
            10)

        self.twist_sub

    @staticmethod
    def msg2text(msg: TwistStamped) -> str:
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

    def __init__(self, node, callback):
        self.control_sub = node.create_subscription(
            NavigationControl,
            'easynav_control',
            callback,
            10)

        self.control_sub

    @staticmethod
    def msg2text(msg: NavigationControl) -> str:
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
            f'Message: {msg.status_message}\n'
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

    def __init__(self, node, callback):
        self.gm_info_sub = node.create_subscription(
            GoalManagerInfo,
            'easynav_manager_info',
            callback,
            10)

        self.gm_info_sub

    @staticmethod
    def msg2text(msg: GoalManagerInfo) -> str:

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


# Mapping of DiagnosticStatus.level (uint8) to (label, color)
DIAG_LEVEL_MAP: dict[int, tuple[str, str]] = {
    DiagnosticStatus.OK: ('OK', 'green'),
    DiagnosticStatus.WARN: ('WARN', 'yellow'),
    DiagnosticStatus.ERROR: ('ERROR', 'red'),
    DiagnosticStatus.STALE: ('STALE', 'red'),
}


class DiagnosticsProcessor():
    """
    Show every diagnostic of EasyNav: the last status of each name, whoever wrote it.

    'diagnostics' has several writers (sensors, planner, localizer, recovery), each with
    the statuses it knows: a message never replaces what the others said.
    """

    # A status nobody repeated for this long is shown as old (writers repeat theirs).
    OLD_AFTER = 5.0

    def __init__(self, node, callback):
        self.node = node
        self.callback = callback
        # name -> (status, when it arrived, by time.monotonic())
        self.statuses: dict = {}
        self.diagnostics_sub = node.create_subscription(
            DiagnosticArray,
            'diagnostics',
            self._on_message,
            10)

        self.diagnostics_sub

    def _on_message(self, msg: DiagnosticArray) -> None:
        self.merge(msg)
        if self.callback:
            self.callback(msg)

    def merge(self, msg: DiagnosticArray, now: float | None = None) -> None:
        """Keep the statuses of `msg`, each in the place of the one with its name."""
        now = time.monotonic() if now is None else now
        for status in msg.status:
            self.statuses[status.name] = (status, now)

    def text(self, now: float | None = None) -> str:
        """Render every status known: the worst first, then by name."""
        return self.render(self.statuses, time.monotonic() if now is None else now)

    @staticmethod
    def status2text(status: DiagnosticStatus, age: float | None = None) -> str:
        label, color = DIAG_LEVEL_MAP.get(status.level, (str(status.level), 'white'))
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

        def level_of(status) -> int:
            level = status.level
            return level if isinstance(level, int) else int.from_bytes(level, 'little')

        lines = []
        for name in sorted(statuses, key=lambda n: (-level_of(statuses[n][0]), n)):
            status, when = statuses[name]
            age = None if now is None else now - when
            lines.append(cls.status2text(
                status, age if age is not None and age > cls.OLD_AFTER else None))
        return '\n'.join(lines)

    @classmethod
    def msg2text(cls, msg: DiagnosticArray) -> str:
        """Render the statuses of one message alone."""
        if not msg.status:
            return 'No diagnostics yet…'
        return '\n'.join(cls.status2text(status) for status in msg.status)

    def destroy(self):
        self.node.destroy_subscription(self.diagnostics_sub)


# Mapping of rcl_interfaces/Log.level (uint8) to (label, color) -- same severity numbering
# rosout itself uses.
LOG_LEVEL_MAP: dict[int, tuple[str, str]] = {
    Log.DEBUG: ('DEBUG', 'white'),
    Log.INFO: ('INFO', 'green'),
    Log.WARN: ('WARN', 'yellow'),
    Log.ERROR: ('ERROR', 'red'),
    Log.FATAL: ('FATAL', 'red'),
}


class MitigationProcessor():
    """
    Subscribes to 'mitigation' (rcl_interfaces/msg/Log).

    Carries what RecoveryMitigationBase::report() logs while a mitigation is active, plus
    DiagnosticRecoveryManager's "resolved" sentinel (level DEBUG, see is_resolved_sentinel) once
    the diagnostic that triggered it clears.
    """

    def __init__(self, node, callback):
        self.node = node
        self.mitigation_sub = node.create_subscription(
            Log,
            'mitigation',
            callback,
            10)

        self.mitigation_sub

    @staticmethod
    def is_resolved_sentinel(msg: Log) -> bool:
        """Check whether msg is the "clear your log" marker, not a report."""
        return msg.level == Log.DEBUG

    @staticmethod
    def msg2line(msg: Log) -> str:
        """Render one Log entry as a single colored line for the Mitigation panel."""
        label, color = LOG_LEVEL_MAP.get(msg.level, (str(msg.level), 'white'))
        return f'[{color}]{label}[/{color}] ' + escape(f'[{msg.name}]: {msg.msg}')

    def destroy(self):
        self.node.destroy_subscription(self.mitigation_sub)


# ---------- Time stats, from the trace CROM keeps of every step and span ----------

def _crom_program() -> str | None:
    """Find the `crom` command: in the PATH, or next to the packages of the environment."""
    found = shutil.which('crom')
    if found:
        return found
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        candidate = os.path.join(prefix, 'bin', 'crom')
        if prefix and os.access(candidate, os.X_OK):
            return candidate
    return None


class CromAsker:
    """
    Ask the `crom` command something again and again, in a thread of its own.

    The screen never waits for it: it shows what `latest()` gives, the last answer read.
    A subclass says what is asked and what is made of the answer, in `poll()`.
    """

    def __init__(self, namespace: str = '/', period: float = 1.0):
        self.namespace = namespace.rstrip('/') if namespace not in ('', '/') else ''
        self.period = period
        self.program = _crom_program()
        self.error: str | None = (
            None if self.program else 'crom not found: source the workspace of CROM')
        self._value = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def start(self) -> None:
        if self._thread is None and self.program:
            self._thread = threading.Thread(
                target=self._loop, name=type(self).__name__, daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _loop(self) -> None:
        while not self._stop.is_set():
            value = self.poll()
            with self._lock:
                self._value = value
            self._stop.wait(self.period)

    def latest(self):
        """Return the last answer read; None before the first."""
        with self._lock:
            return self._value

    def ask(self, *arguments: str) -> str | None:
        """Run `crom <arguments>` now and give what it wrote; None (and `error`) if it failed."""
        if not self.program:
            return None
        what = 'crom ' + ' '.join(arguments[:2])
        try:
            done = subprocess.run(
                [self.program, *arguments], capture_output=True, text=True, timeout=5.0)
        except (OSError, subprocess.SubprocessError) as e:
            self.error = f'{what}: {e}'
            return None
        if done.returncode != 0:
            self.error = (done.stderr or done.stdout).strip() or f'{what} failed'
            return None
        self.error = None
        return done.stdout

    def poll(self):
        raise NotImplementedError


class TraceStats(CromAsker):
    """
    Tell what each step and span of EasyNav took, as `crom trace stats --json` says.

    CROM traces every step of every component and the spans inside them (each plugin's
    update, each costmap filter). Asked once a second, over the last `window` seconds.
    Only the spans of the components in `namespace` (all of them for '/').
    """

    def __init__(self, namespace: str = '/', window: float = 2.0, period: float = 1.0):
        super().__init__(namespace, period)
        self.window = window

    def poll(self):
        """Ask `crom` now (it does not wait: it reads what the components kept)."""
        answer = self.ask('trace', 'stats', '--json', '--seconds', str(self.window))
        if answer is None:
            return []
        try:
            spans = self.spans_of(json.loads(answer))
        except ValueError as e:
            self.error = f'crom trace stats: not JSON ({e})'
            return []
        return self.of_namespace(spans, self.namespace)

    @staticmethod
    def spans_of(answer):
        """Give the spans of what `crom trace stats --json` says: {"version", "spans"}."""
        if isinstance(answer, dict):
            spans = answer.get('spans')
        else:
            spans = answer  # Before the answers of crom had a version: the list itself.
        if not isinstance(spans, list) or not all(
                isinstance(s, dict) and 'span' in s for s in spans):
            raise ValueError('no list of spans in it')
        return spans

    @staticmethod
    def of_namespace(spans, namespace: str):
        """Return the spans of the components in `namespace` ('' for all), by name."""
        mine = [s for s in spans if not namespace or s['span'].startswith(namespace + '/')]
        return sorted(mine, key=lambda s: s['span'])

    @staticmethod
    def rows2text(rows, error: str | None = None) -> str:
        """Make a table of the spans: rate, time taken, shortest-longest period, lateness."""
        def ms(value):
            return '-' if value is None else f'{value / 1e6:.3f}'

        headers = ['span', 'Hz', 'time avg (ms)', 'max', 'p99', 'period (ms)', 'late max (ms)']
        data = []
        for r in rows or []:
            low, high = r.get('period_min_ns'), r.get('period_max_ns')
            period = '-' if low is None or high is None else f'{ms(low)}-{ms(high)}'
            data.append([
                r['span'],
                '-' if r.get('hz') is None else f"{r['hz']:.1f}",
                ms(r.get('time_avg_ns')), ms(r.get('time_max_ns')), ms(r.get('time_p99_ns')),
                period, ms(r.get('late_max_ns')),
            ])
        widths = [max(len(str(c)) for c in col) for col in zip(*([headers] + data))]

        def fmt_row(cells):
            return ' | '.join(str(c).ljust(w) for c, w in zip(cells, widths))

        lines = [fmt_row(headers), '-+-'.join('-' * w for w in widths)]
        lines += [fmt_row(row) for row in data]
        if error:
            lines.append(error)
        elif not data:
            lines.append('Nothing traced yet')
        return '\n'.join(lines)


# ---------- How each component runs, as CROM counts it ----------

class CromPs(CromAsker):
    """
    Tell how each component of EasyNav runs, as `crom ps` says.

    One line per component and per cycle of it: its state, its rate, the steps it made,
    the ones held by a contract, late or skipped, how long a step takes, and whether it
    runs in real time. What the rate monitor and the real-time diagnostics said before.
    """

    def poll(self):
        answer = self.ask('ps')
        if answer is None:
            return ''
        return self.of_namespace(answer, self.namespace)

    @staticmethod
    def of_namespace(table: str, namespace: str) -> str:
        """Return the heading and the lines of the components in `namespace` ('' for all)."""
        lines = table.splitlines()
        if not namespace or not lines:
            return table.rstrip('\n')
        kept = [lines[0]]
        mine = False
        for line in lines[1:]:
            if line[:1].isspace():
                # A line that goes on with the component above.
                if mine:
                    kept.append(line)
                continue
            mine = line.startswith(namespace + '/')
            if mine:
                kept.append(line)
        return '\n'.join(kept)

    @staticmethod
    def text(table: str | None, error: str | None = None) -> str:
        if error:
            return error
        if not table:
            return 'Nothing runs yet'
        return table


# ---------- What was the NavState: every "<topic>/stringview" ----------

STRINGVIEW_SUFFIX = '/stringview'


class StringViewsProcessor:
    """
    Show the text of what EasyNav knows: every topic that ends in "/stringview".

    EasyNav writes on "<topic>/stringview" what each of its topics says (what the NavState
    printers said), latched and only while somebody reads it. They are found as they appear
    and shown in the order of their names.
    """

    def __init__(self, node, callback=None):
        self.node = node
        self.callback = callback
        self.texts: dict[str, str] = {}
        self.subs = {}
        self.qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def discover(self) -> None:
        """Subscribe to the views that appeared since the last call."""
        for name, types in self.node.get_topic_names_and_types():
            if name.endswith(STRINGVIEW_SUFFIX) and name not in self.subs and \
                    'std_msgs/msg/String' in types:
                self.subs[name] = self.node.create_subscription(
                    String, name, lambda msg, topic=name: self._on_text(topic, msg), self.qos)

    def _on_text(self, topic: str, msg: String) -> None:
        self.texts[topic] = msg.data
        if self.callback:
            self.callback()

    @staticmethod
    def render(texts: dict, markup: bool = True) -> str:
        """
        Render every view, in the order of the names of their topics.

        With `markup`, for a screen that takes it (the names in bold, the text escaped);
        without, the text as it is, for a terminal.
        """
        if not texts:
            return 'Waiting for "<topic>/stringview" topics…'
        blocks = []
        for topic in sorted(texts):
            name = topic[:-len(STRINGVIEW_SUFFIX)]
            if markup:
                blocks.append(f'[b]{escape(name)}[/b]\n{escape(texts[topic])}')
            else:
                blocks.append(f'{name}\n{texts[topic]}')
        return '\n\n'.join(blocks)

    def destroy(self) -> None:
        for sub in self.subs.values():
            self.node.destroy_subscription(sub)
        self.subs.clear()
