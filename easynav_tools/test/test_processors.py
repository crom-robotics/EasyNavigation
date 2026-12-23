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

"""Unit tests of what the tools show of each message and of what CROM counts (no node)."""

import json
import math

from builtin_interfaces.msg import Duration
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from easynav_interfaces.msg import GoalManagerInfo, NavigationControl
from easynav_tools.cli.verb_utils import bbcode_to_ansi
from easynav_tools.controller import crom_stats
from easynav_tools.controller.crom_stats import ps2text, TraceStats
from easynav_tools.controller.processors import (
    _fmt_duration,
    _fmt_pose,
    _quat_to_yaw,
    DiagnosticsProcessor,
    EasyNavControlProcessor,
    GoalManagerInfoProcessor,
    MitigationProcessor,
    NavStateProcessor,
    TwistProcessor,
    TwistStampedProcessor,
)
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Twist, TwistStamped
from nav_msgs.msg import Goals
import pytest
from rcl_interfaces.msg import Log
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


@pytest.mark.parametrize('color', [True, False])
def test_bbcode_brackets_that_were_text_are_kept(color):
    result = bbcode_to_ansi('[red]x[/red] in \\[map] \\[/red]', enable_color=color)
    assert result.endswith(' in [map] [/red]') and '\\' not in result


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


def test_easynavcontrol_the_message_is_text_not_markup():
    msg = NavigationControl(status_message='no path in [map] [/]')
    text = EasyNavControlProcessor.msg2text(msg)
    assert 'no path in \\[map] \\[/]' in text
    assert 'no path in [map] [/]' in bbcode_to_ansi(text, enable_color=True)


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


def test_trace_stats_only_the_spans_of_its_namespace_in_order(tmp_path):
    answer = json.dumps({'version': 1, 'spans': SPANS})
    for namespace, seen in (('/robot1', 2), ('/robot1/', 2), ('/', 3), ('', 3), ('/robot', 0)):
        stats = TraceStats(namespace)
        stats.program = _fake_crom(tmp_path, f"echo '{answer}'")
        names = [s['span'] for s in stats.poll()]
        assert len(names) == seen and names == sorted(names), namespace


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
    assert stats.poll() == [] and 'crom not found' in stats.error
    stats.program = str(tmp_path / 'gone')
    assert stats.poll() == [] and 'gone' in stats.error


def test_trace_stats_finds_crom_in_the_path_or_next_to_the_packages(tmp_path, monkeypatch):
    (tmp_path / 'bin').mkdir()
    program = _fake_crom(tmp_path / 'bin', 'true')
    monkeypatch.setenv('PATH', str(tmp_path / 'bin'))
    assert crom_stats._crom_program() == program
    monkeypatch.setenv('PATH', '/nowhere')
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'/nowhere:{tmp_path}')
    assert crom_stats._crom_program() == program
    monkeypatch.setenv('AMENT_PREFIX_PATH', '')
    assert crom_stats._crom_program() is None


# ─────────────────────────────────────────────────────────────────────
# NavStateProcessor: the text of 'easynav_navstate'
# ─────────────────────────────────────────────────────────────────────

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


def test_navstate_before_the_first_text_it_says_it_waits():
    assert NavStateProcessor.render(None) == NavStateProcessor.WAITING
    assert NavStateProcessor.TOPIC in NavStateProcessor.WAITING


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


def test_diagnostics_says_it_waits_when_there_are_none():
    assert 'No diagnostics' in DiagnosticsProcessor().text()
    assert 'No diagnostics' in DiagnosticsProcessor.msg2text(DiagnosticArray())


def test_diagnostics_of_one_writer_do_not_replace_those_of_another():
    processor = DiagnosticsProcessor()
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=0.0)
    processor.merge(_diagnostics(('localizer', DiagnosticStatus.OK, 'converged', {})), now=1.0)
    processor.merge(_diagnostics(('path', DiagnosticStatus.OK, 'valid', {})), now=1.0)
    text = processor.text(now=1.0)
    assert 'sensors' in text and 'localizer' in text and 'path' in text
    assert len(text.splitlines()) == 3


def test_diagnostics_a_new_status_takes_the_place_of_the_one_with_its_name():
    processor = DiagnosticsProcessor()
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=0.0)
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.ERROR, 'laser stale', {})), now=1.0)
    text = processor.text(now=1.0)
    assert 'laser stale' in text and 'all fresh' not in text
    assert len(text.splitlines()) == 1


def test_diagnostics_the_worst_first_then_by_name():
    processor = DiagnosticsProcessor()
    processor.merge(_diagnostics(
        ('b_ok', DiagnosticStatus.OK, '', {}),
        ('a_ok', DiagnosticStatus.OK, '', {}),
        ('warned', DiagnosticStatus.WARN, '', {}),
        ('failed', DiagnosticStatus.ERROR, '', {}),
        ('stale', DiagnosticStatus.STALE, '', {})), now=0.0)
    names = [line.split('[', 3)[3].split(']')[0] for line in processor.text(now=0.0).splitlines()]
    assert names == ['stale', 'failed', 'warned', 'a_ok', 'b_ok']


def test_diagnostics_show_their_values_and_text_is_not_taken_as_markup():
    processor = DiagnosticsProcessor()
    processor.merge(_diagnostics(
        ('localizer', DiagnosticStatus.WARN, 'in [map]', {'covariance_trace': '0.3'})), now=0.0)
    text = processor.text(now=0.0)
    assert '[yellow]WARN[/yellow]' in text
    assert 'covariance_trace=0.3' in text
    assert '\\[localizer]' in text and 'in \\[map]' in text


def test_diagnostics_what_nobody_repeats_is_shown_as_old():
    processor = DiagnosticsProcessor()
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=0.0)
    assert 'ago' not in processor.text(now=DiagnosticsProcessor.OLD_AFTER)
    assert 'last said 8 s ago' in processor.text(now=8.0)
    processor.merge(_diagnostics(('sensors', DiagnosticStatus.OK, 'all fresh', {})), now=9.0)
    assert 'ago' not in processor.text(now=10.0)


def test_diagnostics_severity_is_the_same_as_bytes_and_as_a_number():
    class Status:
        name, message, hardware_id, values = 'x', '', '', []

    for level, label in ((0, 'OK'), (1, 'WARN'), (2, 'ERROR'), (3, 'STALE'), (7, '7')):
        seen = set()
        for as_said in (level, bytes([level])):  # CROM, rclpy.
            status = Status()
            status.level = as_said
            seen.add(DiagnosticsProcessor.status2text(status))
        assert len(seen) == 1 and f']{label}[' in seen.pop()


# ─────────────────────────────────────────────────────────────────────
# MitigationProcessor
# ─────────────────────────────────────────────────────────────────────

def test_mitigation_lines_and_the_one_that_ends_the_episode():
    said = {Log.DEBUG: 'DEBUG', Log.INFO: 'INFO', Log.WARN: 'WARN', Log.ERROR: 'ERROR',
            Log.FATAL: 'FATAL', 3: '3'}
    for level, label in said.items():
        msg = Log(level=level, name='reflex', msg='back [1 m]')
        assert MitigationProcessor.msg2line(msg).endswith(
            f']{label}[/' + MitigationProcessor.msg2line(msg).split('[/', 1)[1])
        assert '\\[reflex]: back [1 m]' in MitigationProcessor.msg2line(msg)
        assert MitigationProcessor.is_resolved_sentinel(msg) == (level == Log.DEBUG)


# ─────────────────────────────────────────────────────────────────────
# ps2text: how each component runs
# ─────────────────────────────────────────────────────────────────────

CYCLE = {
    'state': 'running', 'lifecycle': 'active', 'rt_priority': None, 'period': 0.005,
    'deadline': 0.005, 'cycle': 9, 'steps': 8, 'held': 1, 'deadline_misses': 2, 'skipped': 3,
    'last_step': 761e-9, 'max_step': 0.0185, 'last_late': 0.0, 'max_late': 0.0,
    'lock_waits': 0, 'lock_max_wait': 0.0, 'lock_max_hold': 0.0, 'allocations': None,
    'cause': None, 'role': None}


def _ps(*nodes, daemon=True, silent=()):
    return {'version': 1, 'daemon': daemon, 'silent': list(silent), 'nodes': [
        {'node': name, 'where': 'local', 'pid': 7, 'alive': True, 'inputs': 1, 'outputs': 2,
         'services': 0, 'retries': 0, 'cycle': cycle} for name, cycle in nodes]}


def test_ps_a_line_per_component_and_cycle_as_crom_says_it():
    lines = ps2text(_ps(('/system_node', CYCLE), ('/talker', None))).splitlines()
    assert lines[0].split() == [
        'COMPONENT', 'WHERE', 'PID', 'STATE', 'IN', 'OUT', 'SRV', 'RETRY', 'CYCLE']
    assert lines[1].endswith(
        'running: 200 Hz, 8 steps, 1 held, 2 late, 3 skipped, step 761 ns (max 18.5 ms)')
    assert lines[2].split() == ['/talker', 'local', '7', 'alive', '1', '2', '0', '0', '-']
    assert lines[1].index('local') == lines[2].index('local'), 'columns that align'


def test_ps_what_only_some_cycles_have_is_said_when_there_is():
    cycle = CYCLE | {
        'state': 'inactive', 'cause': 'late', 'rt_priority': 80, 'period': 0.4,
        'lock_waits': 2, 'lock_max_wait': 0.0018, 'lock_max_hold': 1.5, 'allocations': 0,
        'role': 'loop rt'}
    text = ps2text(_ps(('/a', cycle)))
    assert 'inactive (late) rt80: 2.5 Hz' in text
    assert text.endswith(
        ', guarded: 2 waits (max 1.8 ms), held max 1.5 s, allocated in steps: 0 [loop rt]')
    assert ' 0.0 Hz' in ps2text(_ps(('/a', CYCLE | {'period': 0.0})))


def test_ps_only_the_components_of_its_namespace():
    answer = _ps(('/robot1/a', None), ('/robot1/b', None), ('/robot10/a', None), ('/c', None))
    names = [line.split()[0] for line in ps2text(answer, '/robot1').splitlines()[1:]]
    assert names == ['/robot1/a', '/robot1/b']
    assert len(ps2text(answer, '/').splitlines()) == 5
    assert ps2text(answer, '/robot') == 'Nothing runs yet'
    assert ps2text(_ps()) == 'Nothing runs yet'


def test_ps_says_who_does_not_answer():
    text = ps2text(_ps(('/a', None), daemon=False, silent=[{'host': 'pi', 'why': 'gone'}]))
    assert 'crom@pi: no answer (gone)' in text and 'cromd is not running' in text
