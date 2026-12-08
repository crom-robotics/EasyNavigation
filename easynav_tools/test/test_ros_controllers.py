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

from builtin_interfaces.msg import Duration
from easynav_interfaces.msg import GoalManagerInfo, NavigationControl
from easynav_tools.cli.verb_utils import bbcode_to_ansi
from easynav_tools.controller.ros_controllers import (
    _fmt_duration,
    _fmt_pose,
    _quat_to_yaw,
    EasyNavControlProcessor,
    GoalManagerInfoProcessor,
    StringViewsProcessor,
    TraceStats,
    TwistProcessor,
    TwistStampedProcessor,
)
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Twist, TwistStamped
from nav_msgs.msg import Goals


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
# StringViewsProcessor: what was the NavState
# ─────────────────────────────────────────────────────────────────────

def test_stringviews_in_the_order_of_their_topics():
    text = StringViewsProcessor.render({
        '/plan/stringview': 'Path with 3 poses',
        '/goals/stringview': 'Goals 1 with :',
        '/odometry/filtered/stringview': 'Odometry with pose: (x: 1.000)',
    })
    order = [text.index(name) for name in (
        '[b]/goals[/b]', '[b]/odometry/filtered[/b]', '[b]/plan[/b]')]
    assert order == sorted(order)
    assert 'Path with 3 poses' in text


def test_stringviews_text_is_not_taken_as_markup():
    text = StringViewsProcessor.render({'/x/stringview': 'in frame [map]'})
    assert 'in frame \\[map]' in text


def test_stringviews_says_it_waits_when_there_are_none():
    assert 'stringview' in StringViewsProcessor.render({})
