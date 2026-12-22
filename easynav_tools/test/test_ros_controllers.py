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

"""Unit tests for easynav_tools utility functions (no ROS node required)."""

import json
import math
import time

from builtin_interfaces.msg import Duration
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from easynav_interfaces.msg import GoalManagerInfo, NavigationControl
from easynav_tools.cli.verb_utils import bbcode_to_ansi
from easynav_tools.controller.ros_controllers import (
    _fmt_duration,
    _fmt_pose,
    _quat_to_yaw,
    CromPs,
    DiagnosticsProcessor,
    EasyNavControlProcessor,
    GoalManagerInfoProcessor,
    NavStateProcessor,
    TraceStats,
    TwistProcessor,
    TwistStampedProcessor,
)
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Twist, TwistStamped
from nav_msgs.msg import Goals
from std_msgs.msg import String


# ─────────────────────────────────────────────────────────────────────
# bbcode_to_ansi
# ─────────────────────────────────────────────────────────────────────

def test_bbcode_color_disabled_strips_known_tag():
    result = bbcode_to_ansi('[red]hello[/red]', enable_color=False)
    assert result == 'hello'


def test_bbcode_color_disabled_strips_nested_tags():
    result = bbcode_to_ansi('[bold][green]text[/green][/bold]', enable_color=False)
    assert result == 'text'


def test_bbcode_color_disabled_no_tags_unchanged():
    result = bbcode_to_ansi('plain text', enable_color=False)
    assert result == 'plain text'


def test_bbcode_color_disabled_strips_unknown_tag():
    result = bbcode_to_ansi('[unknown]val[/unknown]', enable_color=False)
    assert result == 'val'


def test_bbcode_color_enabled_red():
    result = bbcode_to_ansi('[red]hello[/red]', enable_color=True)
    assert '\033[31m' in result
    assert 'hello' in result
    assert '\033[0m' in result


def test_bbcode_color_enabled_green():
    result = bbcode_to_ansi('[green]ok[/green]', enable_color=True)
    assert '\033[32m' in result


def test_bbcode_color_enabled_bold():
    result = bbcode_to_ansi('[bold]text[/bold]', enable_color=True)
    assert '\033[1m' in result


def test_bbcode_color_enabled_unknown_tag_stripped():
    result = bbcode_to_ansi('[unknown]val[/unknown]', enable_color=True)
    assert result == 'val'


# ─────────────────────────────────────────────────────────────────────
# TwistProcessor.msg2text
# ─────────────────────────────────────────────────────────────────────

def test_twist_msg2text_contains_header():
    msg = Twist()
    text = TwistProcessor.msg2text(msg)
    assert 'Twist' in text


def test_twist_msg2text_linear_values():
    msg = Twist()
    msg.linear.x = 1.0
    msg.linear.y = 0.5
    msg.linear.z = 0.0
    text = TwistProcessor.msg2text(msg)
    assert '1.000' in text
    assert '0.500' in text


def test_twist_msg2text_angular_values():
    msg = Twist()
    msg.angular.z = 0.3
    text = TwistProcessor.msg2text(msg)
    assert '0.300' in text


def test_twist_msg2text_zero_message():
    msg = Twist()
    text = TwistProcessor.msg2text(msg)
    assert '0.000' in text


# ─────────────────────────────────────────────────────────────────────
# TwistStampedProcessor.msg2text
# ─────────────────────────────────────────────────────────────────────

def test_twiststamped_msg2text_contains_header():
    msg = TwistStamped()
    text = TwistStampedProcessor.msg2text(msg)
    assert 'TwistStamped' in text


def test_twiststamped_msg2text_linear_values():
    msg = TwistStamped()
    msg.twist.linear.x = 2.0
    msg.twist.angular.z = -0.5
    text = TwistStampedProcessor.msg2text(msg)
    assert '2.000' in text
    assert '-0.500' in text


def test_twiststamped_msg2text_zero():
    msg = TwistStamped()
    text = TwistStampedProcessor.msg2text(msg)
    assert '0.000' in text


# ─────────────────────────────────────────────────────────────────────
# EasyNavControlProcessor.msg2text
# ─────────────────────────────────────────────────────────────────────

def test_easynavcontrol_all_known_types():
    for type_val in range(9):  # REQUEST .. ERROR
        msg = NavigationControl()
        msg.type = type_val
        msg.status_message = 'test'
        text = EasyNavControlProcessor.msg2text(msg)
        assert 'Type:' in text


def test_easynavcontrol_unknown_type():
    msg = NavigationControl()
    msg.type = 99
    msg.status_message = ''
    text = EasyNavControlProcessor.msg2text(msg)
    assert 'Type:' in text
    assert '99' in text


def test_easynavcontrol_with_current_pose():
    msg = NavigationControl()
    msg.type = 3  # FEEDBACK
    msg.status_message = 'moving'
    msg.current_pose = PoseStamped()
    msg.current_pose.pose.position.x = 3.0
    msg.current_pose.pose.position.y = 4.0
    msg.current_pose.pose.orientation.w = 1.0
    text = EasyNavControlProcessor.msg2text(msg)
    assert '3.000' in text


def test_easynavcontrol_distance_fields():
    msg = NavigationControl()
    msg.type = 4  # FINISHED
    msg.status_message = 'done'
    msg.distance_covered = 5.5
    msg.distance_to_goal = 2.2
    text = EasyNavControlProcessor.msg2text(msg)
    assert '5.500' in text
    assert '2.200' in text


# ─────────────────────────────────────────────────────────────────────
# GoalManagerInfoProcessor.msg2text
# ─────────────────────────────────────────────────────────────────────

def test_goalmanagerinfo_idle_no_goals():
    msg = GoalManagerInfo()
    msg.status = 0  # IDLE
    msg.position_distance = 0.1
    msg.position_tolerance = 0.5
    msg.angle_distance = 0.01
    msg.angle_tolerance = 0.1
    msg.goals = Goals()
    msg.goals.goals = []
    text = GoalManagerInfoProcessor.msg2text(msg)
    assert 'IDLE' in text
    assert 'First goal: —' in text


def test_goalmanagerinfo_active_with_goal():
    msg = GoalManagerInfo()
    msg.status = 1  # ACTIVE
    msg.position_distance = 0.1
    msg.position_tolerance = 0.5
    msg.angle_distance = 0.0
    msg.angle_tolerance = 0.2
    ps = PoseStamped()
    ps.pose.position.x = 1.0
    ps.pose.position.y = 2.0
    ps.pose.position.z = 0.0
    ps.pose.orientation.w = 1.0
    goals = Goals()
    goals.goals = [ps]
    msg.goals = goals
    text = GoalManagerInfoProcessor.msg2text(msg)
    assert 'ACTIVE' in text
    assert 'x=1.000' in text


def test_goalmanagerinfo_position_within_tolerance():
    msg = GoalManagerInfo()
    msg.status = 1
    msg.position_distance = 0.05
    msg.position_tolerance = 0.2
    msg.angle_distance = 0.01
    msg.angle_tolerance = 0.1
    msg.goals = Goals()
    msg.goals.goals = []
    text = GoalManagerInfoProcessor.msg2text(msg)
    assert '[green]Position:' in text


def test_goalmanagerinfo_position_outside_tolerance():
    msg = GoalManagerInfo()
    msg.status = 0
    msg.position_distance = 1.0
    msg.position_tolerance = 0.2
    msg.angle_distance = 0.01
    msg.angle_tolerance = 0.1
    msg.goals = Goals()
    msg.goals.goals = []
    text = GoalManagerInfoProcessor.msg2text(msg)
    # Position line should NOT be green when outside tolerance
    assert '[green]Position:' not in text


def test_goalmanagerinfo_all_within_tolerance_angle_green():
    msg = GoalManagerInfo()
    msg.status = 1
    msg.position_distance = 0.05
    msg.position_tolerance = 0.2
    msg.angle_distance = 0.01
    msg.angle_tolerance = 0.1
    msg.goals = Goals()
    msg.goals.goals = []
    text = GoalManagerInfoProcessor.msg2text(msg)
    assert '[green]Angle:' in text


# ─────────────────────────────────────────────────────────────────────
# _quat_to_yaw
# ─────────────────────────────────────────────────────────────────────

def test_quat_to_yaw_identity():
    q = Quaternion()
    q.x, q.y, q.z, q.w = 0.0, 0.0, 0.0, 1.0
    assert abs(_quat_to_yaw(q)) < 1e-9


def test_quat_to_yaw_90_degrees():
    q = Quaternion()
    q.x, q.y = 0.0, 0.0
    q.z = math.sin(math.pi / 4)
    q.w = math.cos(math.pi / 4)
    yaw = _quat_to_yaw(q)
    assert abs(yaw - math.pi / 2) < 1e-6


def test_quat_to_yaw_180_degrees():
    q = Quaternion()
    q.x, q.y, q.z, q.w = 0.0, 0.0, 1.0, 0.0
    yaw = _quat_to_yaw(q)
    assert abs(abs(yaw) - math.pi) < 1e-6


def test_quat_to_yaw_minus_90_degrees():
    q = Quaternion()
    q.x, q.y = 0.0, 0.0
    q.z = math.sin(-math.pi / 4)
    q.w = math.cos(-math.pi / 4)
    yaw = _quat_to_yaw(q)
    assert abs(yaw + math.pi / 2) < 1e-6


# ─────────────────────────────────────────────────────────────────────
# _fmt_duration
# ─────────────────────────────────────────────────────────────────────

def test_fmt_duration_zero():
    d = Duration()
    d.sec, d.nanosec = 0, 0
    assert _fmt_duration(d) == '0.000s'


def test_fmt_duration_half_second():
    d = Duration()
    d.sec, d.nanosec = 0, 500_000_000
    assert _fmt_duration(d) == '0.500s'


def test_fmt_duration_one_second():
    d = Duration()
    d.sec, d.nanosec = 1, 0
    assert _fmt_duration(d) == '1.000s'


def test_fmt_duration_one_and_a_quarter():
    d = Duration()
    d.sec, d.nanosec = 1, 250_000_000
    assert _fmt_duration(d) == '1.250s'


def test_fmt_duration_fallback_on_bad_input():
    result = _fmt_duration('not_a_duration')
    assert isinstance(result, str)


# ─────────────────────────────────────────────────────────────────────
# _fmt_pose
# ─────────────────────────────────────────────────────────────────────

def test_fmt_pose_with_posestamped():
    ps = PoseStamped()
    ps.pose.position.x = 1.0
    ps.pose.position.y = 2.0
    ps.pose.position.z = 0.5
    ps.pose.orientation.x = 0.0
    ps.pose.orientation.y = 0.0
    ps.pose.orientation.z = 0.0
    ps.pose.orientation.w = 1.0
    result = _fmt_pose(ps)
    assert 'pos=(1.000, 2.000, 0.500)' in result


def test_fmt_pose_with_pose_object():
    p = Pose()
    p.position.x = 3.0
    p.position.y = 4.0
    p.position.z = 0.0
    p.orientation.w = 1.0
    result = _fmt_pose(p)
    assert 'pos=(3.000, 4.000, 0.000)' in result


def test_fmt_pose_fallback_on_bad_input():
    result = _fmt_pose('bad_pose')
    assert isinstance(result, str)


# ─────────────────────────────────────────────────────────────────────
# TraceStats: what CROM traced of every step and span
# ─────────────────────────────────────────────────────────────────────

SPANS = [
    {'span': '/robot1/planner_node:astar.update', 'count': 9, 'hz': 3.0,
     'time_avg_ns': 623600, 'time_max_ns': 754600, 'time_p99_ns': 754600,
     'period_avg_ns': 332850000, 'period_min_ns': 325690000, 'period_max_ns': 338940000,
     'late_max_ns': None},
    {'span': '/robot1/controller_node:rt', 'count': 90, 'hz': 30.0,
     'time_avg_ns': 25700, 'time_max_ns': 77400, 'time_p99_ns': 61100,
     'period_avg_ns': 33320000, 'period_min_ns': 29650000, 'period_max_ns': 35580000,
     'late_max_ns': 258600},
    {'span': '/robot2/controller_node:rt', 'count': 1, 'hz': None,
     'time_avg_ns': 1000, 'time_max_ns': 1000, 'time_p99_ns': 1000,
     'period_avg_ns': None, 'period_min_ns': None, 'period_max_ns': None,
     'late_max_ns': None},
]


def test_trace_stats_table_in_milliseconds_with_dashes_where_there_is_none():
    text = TraceStats.rows2text(SPANS)
    lines = text.split('\n')
    assert lines[0].split(' | ')[0].strip() == 'span'
    assert 'time avg (ms)' in lines[0] and 'late max (ms)' in lines[0]
    rt = next(line for line in lines if line.startswith('/robot1/controller_node:rt'))
    cells = [c.strip() for c in rt.split(' | ')]
    assert cells[1:] == ['30.0', '0.026', '0.077', '0.061', '29.650-35.580', '0.259']
    once = next(line for line in lines if line.startswith('/robot2'))
    assert [c.strip() for c in once.split(' | ')][1] == '-'
    assert [c.strip() for c in once.split(' | ')][5] == '-', 'seen once: no period'
    # Every line as wide as the others: columns that align.
    assert len({len(line) for line in lines}) == 1


def test_trace_stats_table_says_why_it_is_empty():
    assert TraceStats.rows2text([]).endswith('Nothing traced yet')
    assert TraceStats.rows2text(None).endswith('Nothing traced yet')
    assert TraceStats.rows2text([], 'crom not found').endswith('crom not found')


def test_trace_stats_only_the_spans_of_its_namespace_in_order():
    mine = TraceStats.of_namespace(SPANS, '/robot1')
    assert [s['span'] for s in mine] == [
        '/robot1/controller_node:rt', '/robot1/planner_node:astar.update']
    assert len(TraceStats.of_namespace(SPANS, '')) == 3
    assert TraceStats('/').namespace == '' and TraceStats('/robot1/').namespace == '/robot1'


def _fake_crom(tmp_path, body):
    program = tmp_path / 'crom'
    program.write_text('#!/bin/sh\n' + body + '\n')
    program.chmod(0o755)
    return str(program)


def test_trace_stats_reads_the_answer_of_crom_with_its_version(tmp_path):
    stats = TraceStats('/robot1')
    answer = {'version': 1, 'spans': SPANS}
    stats.program = _fake_crom(tmp_path, "echo '" + json.dumps(answer) + "'")
    assert [s['span'] for s in stats.poll()] == [
        '/robot1/controller_node:rt', '/robot1/planner_node:astar.update']
    assert stats.error is None
    # What crom says on its error output (spans overwritten) is not part of the answer.
    stats.program = _fake_crom(
        tmp_path, "echo 'crom: 13 spans were overwritten' >&2; echo '" + json.dumps(answer) + "'")
    assert len(stats.poll()) == 2 and stats.error is None


def test_trace_stats_an_answer_without_spans_is_told_not_shown(tmp_path):
    stats = TraceStats()
    for wrong in ('{"version": 1}', '{"version": 1, "spans": 3}', '[1, 2]', '"text"',
                  '[{"hz": 2.0}]'):
        stats.program = _fake_crom(tmp_path, f"echo '{wrong}'")
        assert stats.poll() == [], wrong
        assert 'not JSON' in stats.error, wrong
    stats.program = _fake_crom(tmp_path, "echo '{\"version\": 1, \"spans\": []}'")
    assert stats.poll() == [] and stats.error is None


def test_trace_stats_asks_crom_and_tells_when_it_cannot(tmp_path):
    stats = TraceStats('/robot1')
    stats.program = _fake_crom(tmp_path, "echo '" + json.dumps(SPANS) + "'")
    assert [s['span'] for s in stats.poll()] == [
        '/robot1/controller_node:rt', '/robot1/planner_node:astar.update']
    assert stats.error is None
    stats.program = _fake_crom(tmp_path, 'echo "no domain" >&2; exit 1')
    assert stats.poll() == [] and stats.error == 'no domain'
    stats.program = _fake_crom(tmp_path, 'echo not json')
    assert stats.poll() == [] and 'not JSON' in stats.error
    stats.program = None
    assert stats.poll() == []


# ─────────────────────────────────────────────────────────────────────
# NavStateProcessor: the text of 'easynav_navstate'
# ─────────────────────────────────────────────────────────────────────

class _FakeNode:
    """Keeps what was subscribed and destroyed, without a graph."""

    def __init__(self):
        self.subscriptions = []
        self.destroyed = []

    def create_subscription(self, msg_type, topic, callback, qos):
        sub = {'type': msg_type, 'topic': topic, 'callback': callback, 'qos': qos}
        self.subscriptions.append(sub)
        return sub

    def destroy_subscription(self, sub):
        self.destroyed.append(sub)


# What debug_string() of the NavState writes: "key = value" lines sorted by key.
NAVSTATE_TEXT = (
    'cmd_vel = <geometry_msgs::msg::TwistStamped>\n'
    'goals = Goals 2 in frame [map]:\n'
    '  0: (1.000, 2.000, 0.000)\n'
    '  1: (3.000, 4.000, 1.571)\n'
    'navigation_state = 1\n'
    'robot_pose = Odometry with pose: (x: 1.000, y: 2.000, yaw: 0.500) in [map]\n'
)


def test_navstate_msg2text_is_the_text_of_the_message():
    assert NavStateProcessor.msg2text(String(data=NAVSTATE_TEXT)) == NAVSTATE_TEXT
    assert NavStateProcessor.msg2text(String()) == ''


def test_navstate_subscribes_to_the_one_topic_in_the_namespace_of_the_node():
    node = _FakeNode()
    NavStateProcessor(node, lambda msg: None)
    assert len(node.subscriptions) == 1
    sub = node.subscriptions[0]
    # Relative: in the namespace of EasyNav, where the tool was sent with __ns.
    assert sub['topic'] == 'easynav_navstate'
    assert sub['type'] is String


def test_navstate_no_text_before_the_first_message():
    processor = NavStateProcessor(_FakeNode(), None)
    assert processor.text is None
    assert NavStateProcessor.render(processor.text) == NavStateProcessor.WAITING
    assert 'easynav_navstate' in NavStateProcessor.WAITING


def test_navstate_keeps_the_last_text_and_tells_its_callback():
    node = _FakeNode()
    seen = []
    processor = NavStateProcessor(node, seen.append)
    deliver = node.subscriptions[0]['callback']
    first, second = String(data='a = 1\n'), String(data='b = 2\n')
    deliver(first)
    assert processor.text == 'a = 1\n' and seen == [first]
    deliver(second)
    # The new text takes the place of the previous: nothing of it stays.
    assert processor.text == 'b = 2\n' and seen == [first, second]
    assert 'a = 1' not in NavStateProcessor.render(processor.text)


def test_navstate_without_a_callback_still_keeps_the_text():
    node = _FakeNode()
    processor = NavStateProcessor(node)
    node.subscriptions[0]['callback'](String(data='a = 1\n'))
    assert processor.text == 'a = 1\n'


def test_navstate_an_empty_text_is_said_not_shown_as_nothing():
    for empty in ('', '\n', '  \n\n'):
        assert NavStateProcessor.render(empty) == NavStateProcessor.EMPTY, repr(empty)
    assert NavStateProcessor.EMPTY != NavStateProcessor.WAITING


def test_navstate_one_key():
    assert NavStateProcessor.render('navigation_state = 0\n') == 'navigation_state = 0'


def test_navstate_many_keys_stay_in_the_order_they_came():
    text = ''.join(f'key_{i:03d} = {i}\n' for i in range(200))
    lines = NavStateProcessor.render(text).split('\n')
    assert len(lines) == 200
    assert lines == sorted(lines)
    assert lines[0] == 'key_000 = 0' and lines[-1] == 'key_199 = 199'


def test_navstate_multi_line_values_keep_their_lines_and_indentation():
    lines = NavStateProcessor.render(NAVSTATE_TEXT).split('\n')
    at = lines.index('goals = Goals 2 in frame [map]:')
    assert lines[at + 1] == '  0: (1.000, 2.000, 0.000)'
    assert lines[at + 2] == '  1: (3.000, 4.000, 1.571)'
    assert lines[at + 3] == 'navigation_state = 1'


def test_navstate_text_is_kept_as_it_is_brackets_and_all():
    text = 'frame = [map]\nodd = [red]x[/red] [/] [b \\[ é ñ → \\\nt = <std::vector<int>>\n'
    assert NavStateProcessor.render(text) == text[:-1]
    # A key whose type has no printer shows as its type.
    assert '<geometry_msgs::msg::TwistStamped>' in NavStateProcessor.render(NAVSTATE_TEXT)


def test_navstate_only_the_ending_new_lines_are_dropped():
    assert NavStateProcessor.render('\n  a = 1\n\nb = 2\n\n\n') == '\n  a = 1\n\nb = 2'
    assert NavStateProcessor.render('a = 1') == 'a = 1'


def test_navstate_a_very_long_text_is_not_cut():
    text = ''.join(f'key_{i:06d} = ' + 'x' * 90 + '\n' for i in range(20000))
    assert len(text) > 2_000_000
    assert NavStateProcessor.render(text) == text[:-1]
    one_line = 'k = ' + 'y' * 1_000_000
    assert NavStateProcessor.render(one_line) == one_line


def test_navstate_destroy_stops_reading():
    node = _FakeNode()
    processor = NavStateProcessor(node, None)
    processor.destroy()
    # Without a reader EasyNav stops making the text.
    assert node.destroyed == [node.subscriptions[0]]


# ─────────────────────────────────────────────────────────────────────
# DiagnosticsProcessor: every writer says its own statuses
# ─────────────────────────────────────────────────────────────────────

def _diagnostics(*statuses):
    msg = DiagnosticArray()
    for name, level, message, values in statuses:
        status = DiagnosticStatus()
        status.name = name
        status.level = level
        status.message = message
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        msg.status.append(status)
    return msg


def _diagnostics_processor():
    processor = DiagnosticsProcessor.__new__(DiagnosticsProcessor)
    processor.statuses = {}
    processor.callback = None
    return processor


def test_diagnostics_says_it_waits_when_there_are_none():
    assert 'No diagnostics' in _diagnostics_processor().text()
    assert 'No diagnostics' in DiagnosticsProcessor.msg2text(DiagnosticArray())


def test_diagnostics_of_one_writer_do_not_replace_those_of_another():
    processor = _diagnostics_processor()
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=0.0)
    processor.merge(_diagnostics(('localizer', DiagnosticStatus.OK, 'converged', {})), now=1.0)
    processor.merge(_diagnostics(('path', DiagnosticStatus.OK, 'valid', {})), now=1.0)
    text = processor.text(now=1.0)
    assert 'sensors' in text and 'localizer' in text and 'path' in text
    assert len(text.splitlines()) == 3


def test_diagnostics_a_new_status_takes_the_place_of_the_one_with_its_name():
    processor = _diagnostics_processor()
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=0.0)
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.ERROR, 'laser stale', {})), now=1.0)
    text = processor.text(now=1.0)
    assert 'laser stale' in text and 'all fresh' not in text
    assert len(text.splitlines()) == 1


def test_diagnostics_the_worst_first_then_by_name():
    processor = _diagnostics_processor()
    processor.merge(_diagnostics(
        ('b_ok', DiagnosticStatus.OK, '', {}),
        ('a_ok', DiagnosticStatus.OK, '', {}),
        ('warned', DiagnosticStatus.WARN, '', {}),
        ('failed', DiagnosticStatus.ERROR, '', {}),
        ('stale', DiagnosticStatus.STALE, '', {})), now=0.0)
    names = [line.split('[', 3)[3].split(']')[0] for line in processor.text(now=0.0).splitlines()]
    assert names == ['stale', 'failed', 'warned', 'a_ok', 'b_ok']


def test_diagnostics_show_their_values_and_text_is_not_taken_as_markup():
    processor = _diagnostics_processor()
    processor.merge(_diagnostics(
        ('localizer', DiagnosticStatus.WARN, 'in [map]', {'covariance_trace': '0.3'})), now=0.0)
    text = processor.text(now=0.0)
    assert '[yellow]WARN[/yellow]' in text
    assert 'covariance_trace=0.3' in text
    assert '\\[localizer]' in text and 'in \\[map]' in text


def test_diagnostics_what_nobody_repeats_is_shown_as_old():
    processor = _diagnostics_processor()
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=0.0)
    assert 'ago' not in processor.text(now=DiagnosticsProcessor.OLD_AFTER)
    assert 'last said 8 s ago' in processor.text(now=8.0)
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=9.0)
    assert 'ago' not in processor.text(now=10.0)


# ─────────────────────────────────────────────────────────────────────
# CromPs: how each component runs
# ─────────────────────────────────────────────────────────────────────

PS = """COMPONENT              WHERE  PID  STATE  IN  OUT  SRV  RETRY  CYCLE
/robot1/controller_node  local  7    alive  3   2    -    0      running rt80: 30.0 Hz
/robot1/system_node      local  7    alive  1   4    -    0      running: 200.0 Hz
  it waited 1.8ms for 'particles', held by slow
/robot2/system_node      local  9    alive  1   4    -    0      running: 200.0 Hz
  something of robot2
/talker                  local  3    alive  0   1    -    0      -
"""


def test_crom_ps_everything_without_a_namespace():
    assert CromPs.of_namespace(PS, '') == PS.rstrip('\n')


def test_crom_ps_only_the_components_of_its_namespace_with_their_lines():
    lines = CromPs.of_namespace(PS, '/robot1').splitlines()
    assert lines[0].startswith('COMPONENT')
    assert [line.split()[0] for line in lines[1:3]] == [
        '/robot1/controller_node', '/robot1/system_node']
    assert lines[3].strip().startswith('it waited')
    assert len(lines) == 4


def test_crom_ps_a_namespace_that_is_only_a_prefix_of_another_is_not_it():
    assert len(CromPs.of_namespace(PS, '/robot').splitlines()) == 1


def test_crom_ps_asks_crom_and_tells_when_it_cannot(tmp_path):
    ps = CromPs('/robot2')
    script = tmp_path / 'ps.txt'
    script.write_text(PS)
    ps.program = _fake_crom(tmp_path, f'cat {script}')
    assert '/robot2/system_node' in ps.poll() and '/robot1' not in ps.poll()
    assert ps.error is None
    ps.program = _fake_crom(tmp_path, 'echo "no domain" >&2; exit 1')
    assert ps.poll() == '' and ps.error == 'no domain'
    assert CromPs.text(ps.poll(), ps.error) == 'no domain'
    ps.program = None
    assert ps.poll() == ''


def test_crom_ps_says_when_nothing_runs():
    assert 'Nothing runs' in CromPs.text('')
    assert 'Nothing runs' in CromPs.text(None)
    assert CromPs.text('a table') == 'a table'


def test_crom_asker_keeps_the_last_answer_for_the_screen(tmp_path):
    ps = CromPs()
    assert ps.latest() is None
    ps.program = _fake_crom(tmp_path, 'echo COMPONENT')
    ps.period = 0.01
    ps.start()
    deadline = time.monotonic() + 5.0
    while ps.latest() is None and time.monotonic() < deadline:
        time.sleep(0.01)
    ps.stop()
    assert ps.latest() == 'COMPONENT'
