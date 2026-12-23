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

"""The TUI without a terminal, in a domain of its own where the test writes with CROM."""

import asyncio
import os
import signal
import subprocess
import sys
import textwrap
import time

import crom
from easynav_tools.controller.crom_stats import TraceStats
from easynav_tools.controller.processors import NavStateProcessor
from easynav_tools.tui import app as tui
import pytest
from textual.widgets import Switch

NAVSTATE = (
    'goals = Goals 2 in frame [map]:\n'
    '  0: (1.000, 2.000, 0.000)\n'
    'odd = [red]x[/red] [/] [b \\[x] [@click=app.quit]q[/]\n'
    'points = <easynav::PointPerceptions>\n'
)

# What the TUI sees of EasyNav: the cycles of /system_node and its text.
EASYNAV = """
    import crom, sys
    crom.init()
    system = crom.Component('system_node', sys.argv[2])
    text = system.connect_out('std_msgs/msg/String', 'easynav_navstate')
    system.run(lambda cycle: text.set(crom.message('std_msgs/msg/String')(
        data=f'{sys.argv[1]} = {cycle.number}')), hz=20.0)
"""


def message(ros_type, /, **fields):
    return crom.message(ros_type)(**fields)


def shown(static) -> str:
    return str(static.content)


async def until(pilot, predicate, what='', timeout=10.0):
    end = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < end, f'never: {what or predicate}'
        await pilot.pause(0.02)


@pytest.fixture
def run_tui(shm_dir, monkeypatch):
    """Give what runs `scenario(app, pilot, robot)`: `robot` is who writes as EasyNav."""
    monkeypatch.setattr(tui.EasyNavTabbedApp, 'LOOK_EVERY', 0.02)

    def run(scenario, namespace='/', trace=lambda stats: []):
        monkeypatch.setattr(TraceStats, 'poll', trace)

        async def main():
            app = tui.EasyNavTabbedApp(['tui', '--ros-args', '-r', f'__ns:={namespace}'])
            async with app.run_test(size=(160, 50)) as pilot:
                with crom.Component('robot', namespace) as robot:
                    await scenario(app, pilot, robot)
        asyncio.run(main())
    return run


@pytest.fixture
def easynav(shm_dir):
    """Give what starts an EasyNav, as far as the TUI sees, in a process of its own."""
    running = []

    def start(key, namespace='/'):
        running.append(subprocess.Popen(
            [sys.executable, '-c', textwrap.dedent(EASYNAV), key, namespace]))
        return running[-1]
    yield start
    for process in running:
        process.kill()
        process.wait()


# ---------- Each topic, from a CROM writer to its panel ----------

def test_an_easynav_of_another_machine_is_not_said_missing(run_tui, monkeypatch):
    # No cycle of /system_node here, but what it says keeps coming.
    monkeypatch.setattr(tui, 'SILENCE', 0.5)

    async def scenario(app, pilot, robot):
        text = robot.connect_out('std_msgs/msg/String', 'easynav_navstate')
        await until(pilot, lambda: 'not running' in shown(app.st_notice), 'said while silent')
        end = time.monotonic() + 2.0
        said = None
        while time.monotonic() < end:
            text.set(message('std_msgs/msg/String', data='goals = none'))
            await pilot.pause(0.05)
            if app.topics['navstate'].heard > 0:
                said = shown(app.st_notice) if app.st_notice.display else ''
        assert 'not running' not in said
        await until(pilot, lambda: 'another machine' in shown(app.st_timestats))
        await until(pilot, lambda: 'not running' in shown(app.st_notice), 'silent again')

    run_tui(scenario)


def test_velocities_are_shown_the_two_kinds_together(run_tui):
    async def scenario(app, pilot, robot):
        assert shown(app.box_twist) == 'Esperando Twist/TwistStamped…'
        plain = robot.connect_out('geometry_msgs/msg/Twist', 'cmd_vel')
        stamped = robot.connect_out('geometry_msgs/msg/TwistStamped', 'cmd_vel_stamped')
        twist = message('geometry_msgs/msg/Twist')
        twist.linear.x = 0.25
        plain.set(twist)
        await until(pilot, lambda: 'x=0.250' in shown(app.box_twist))
        twist.linear.x = -1.5
        stamped.set(message('geometry_msgs/msg/TwistStamped', twist=twist))
        await until(pilot, lambda: 'TwistStamped' in shown(app.box_twist))
        text = shown(app.box_twist)
        assert text.index('x=0.250') < text.index('TwistStamped') < text.index('x=-1.500')
    run_tui(scenario)


def test_control_shows_the_last_of_several_messages(run_tui):
    async def scenario(app, pilot, robot):
        control = robot.connect_out(
            'easynav_interfaces/msg/NavigationControl', 'easynav_control',
            crom.Options(history=100))
        for kind, text in ((0, 'please'), (2, 'going'), (4, 'at [map] [/] end')):
            control.set(message(
                'easynav_interfaces/msg/NavigationControl', type=kind, status_message=text))
        await until(pilot, lambda: 'FINISHED' in shown(app.box_nav_control))
        assert 'at [map] [/] end' in str(app.box_nav_control.render()), 'text, not markup'
    run_tui(scenario)


def test_goal_info_is_shown(run_tui):
    async def scenario(app, pilot, robot):
        info = robot.connect_out('easynav_interfaces/msg/GoalManagerInfo', 'easynav_manager_info')
        goal = message('geometry_msgs/msg/PoseStamped')
        goal.pose.position.x = 3.0
        said = message('easynav_interfaces/msg/GoalManagerInfo', status=1)
        said.goals.goals = [goal, goal]
        info.set(said)
        await until(pilot, lambda: 'ACTIVE' in shown(app.box_goal_info))
        assert 'Goals remaining: 2' in shown(app.box_goal_info)
        assert 'First goal: x=3.000' in shown(app.box_goal_info)
    run_tui(scenario)


def test_navstate_is_shown_as_it_is_each_text_in_the_place_of_the_previous(run_tui):
    async def scenario(app, pilot, robot):
        assert shown(app.st_navstate) == NavStateProcessor.WAITING
        out = robot.connect_out('std_msgs/msg/String', 'easynav_navstate')
        long_text = ''.join(f'key_{i:05d} = ' + 'x' * 300 + '\n' for i in range(2000))
        for text in ('a = 1\n', NAVSTATE, long_text, 'b = 2\n'):
            out.set(message('std_msgs/msg/String', data=text))
            await until(pilot, lambda: shown(app.st_navstate) == text.rstrip('\n'), text[:20])
        out.set(message('std_msgs/msg/String'))
        await until(pilot, lambda: shown(app.st_navstate) == NavStateProcessor.EMPTY)
    run_tui(scenario)


def _diagnostic(name, level, text):
    status = message(
        'diagnostic_msgs/msg/DiagnosticStatus', name=name, level=level, message=text)
    return message('diagnostic_msgs/msg/DiagnosticArray', status=[status])


def test_diagnostics_of_several_writers_are_shown_together(run_tui):
    async def scenario(app, pilot, robot):
        writers = [
            robot.connect_out('diagnostic_msgs/msg/DiagnosticArray', 'diagnostics')
            for _ in range(3)]
        for level, writer in enumerate(writers):
            writer.set(_diagnostic(f'part{level}', level, 'in [map]'))
        await until(pilot, lambda: shown(app.st_diagnostics).count('part') == 3)
        lines = shown(app.st_diagnostics).splitlines()
        assert ['part2' in lines[0], 'part1' in lines[1], 'part0' in lines[2]] == [True] * 3
        writers[2].set(_diagnostic('part2', 0, 'fine again'))
        await until(pilot, lambda: 'fine again' in shown(app.st_diagnostics))
        assert shown(app.st_diagnostics).count('part') == 3
    run_tui(scenario)


def test_mitigation_no_line_is_missed_and_the_end_clears_them(run_tui):
    def line(level, text):
        return message('rcl_interfaces/msg/Log', level=level, name='reflex', msg=text)

    async def scenario(app, pilot, robot):
        out = robot.connect_out('rcl_interfaces/msg/Log', 'mitigation', crom.Options(history=100))
        out.set(line(20, 'first'))
        log = app.rl_mitigation
        await until(pilot, lambda: len(log.lines) == 1)
        for i in range(60):  # All between two looks, or nearly.
            out.set(line(30, f'back {i}'))
        await until(pilot, lambda: len(log.lines) == 61)
        texts = [strip.text.strip() for strip in log.lines]
        assert texts[1:] == [f'WARN [reflex]: back {i}' for i in range(60)]
        out.set(line(10, 'resolved'))
        await until(pilot, lambda: len(log.lines) == 0)
        out.set(line(40, 'again'))
        await until(pilot, lambda: len(log.lines) == 1)
    run_tui(scenario)


# ---------- What may be wrong ----------

def test_it_reads_only_the_easynav_of_its_namespace(run_tui):
    async def scenario(app, pilot, robot):
        with crom.Component('other', '/robot2') as other:
            theirs = other.connect_out('std_msgs/msg/String', 'easynav_navstate')
            theirs.set(message('std_msgs/msg/String', data='theirs = 1'))
            mine = robot.connect_out('std_msgs/msg/String', 'easynav_navstate')
            assert mine.topic == '/robot1/easynav_navstate'
            mine.set(message('std_msgs/msg/String', data='mine = 1'))
            await until(pilot, lambda: shown(app.st_navstate) == 'mine = 1')
            assert theirs.readers == 0 and mine.readers == 1
        await until(pilot, lambda: '/robot1' in shown(app.st_notice))
    run_tui(scenario, '/robot1')


def test_a_topic_of_another_type_is_said_and_the_others_go_on(run_tui):
    async def scenario(app, pilot, robot):
        wrong = robot.connect_out('std_msgs/msg/String', 'cmd_vel')
        wrong.set(message('std_msgs/msg/String'))
        out = robot.connect_out('std_msgs/msg/String', 'easynav_navstate')
        out.set(message('std_msgs/msg/String', data='a = 1'))
        await until(pilot, lambda: shown(app.st_navstate) == 'a = 1')
        await until(pilot, lambda: "'/cmd_vel' exists with a type" in shown(app.st_notice))
        assert app.st_notice.display
        assert shown(app.box_twist) == 'Esperando Twist/TwistStamped…'
    run_tui(scenario)


def test_a_malformed_message_is_said_and_the_next_one_is_read(run_tui):
    async def scenario(app, pilot, robot):
        raw = robot.connect_out_generic('easynav_navstate', 'std_msgs/msg/String')
        raw.set(b'\0\1\0\0\xff\xff')
        await until(pilot, lambda: 'truncated' in shown(app.st_notice))
        assert shown(app.st_navstate) == NavStateProcessor.WAITING
        raw.set(message('std_msgs/msg/String', data='a = 1').encode())
        await until(pilot, lambda: shown(app.st_navstate) == 'a = 1')
        await until(pilot, lambda: 'truncated' not in shown(app.st_notice))
    run_tui(scenario)


def test_easynav_starts_after_the_tui_and_restarts(run_tui, easynav):
    async def scenario(app, pilot, robot):
        await until(pilot, lambda: app.st_notice.display)
        assert 'EasyNav is not running in /' in shown(app.st_notice)
        first = easynav('first')
        await until(pilot, lambda: 'first = ' in shown(app.st_navstate))
        await until(pilot, lambda: not app.st_notice.display, 'the notice goes')
        first.kill()  # Not even a goodbye.
        first.wait()
        await until(pilot, lambda: app.st_notice.display, 'the notice is back')
        easynav('second')
        await until(pilot, lambda: 'second = ' in shown(app.st_navstate))
        await until(pilot, lambda: not app.st_notice.display, 'the notice goes again')
    run_tui(scenario)


# ---------- Switches and tabs ----------

@pytest.mark.parametrize('panel, topic, kind', [
    ('navstate', 'easynav_navstate', 'std_msgs/msg/String'),
    ('diagnostics', 'diagnostics', 'diagnostic_msgs/msg/DiagnosticArray'),
    ('mitigation', 'mitigation', 'rcl_interfaces/msg/Log')])
def test_a_panel_switched_off_reads_nothing_and_on_reads_again(run_tui, panel, topic, kind):
    async def scenario(app, pilot, robot):
        out = robot.connect_out(kind, topic)
        await until(pilot, lambda: out.readers == 1)
        for on in (False, True, False, True):
            app.query_one(f'#sw_{panel}', Switch).value = on
            await until(pilot, lambda: out.readers == int(on), f'{on}')
            await pilot.pause(0.1)
            assert out.readers == int(on)
    run_tui(scenario)


def test_the_navstate_comes_back_with_its_switch(run_tui):
    async def scenario(app, pilot, robot):
        out = robot.connect_out('std_msgs/msg/String', 'easynav_navstate')
        out.set(message('std_msgs/msg/String', data='a = [map]'))
        await until(pilot, lambda: shown(app.st_navstate) == 'a = [map]')
        switch = app.query_one('#sw_navstate', Switch)
        switch.value = False
        await until(pilot, lambda: shown(app.st_navstate) == '')
        out.set(message('std_msgs/msg/String', data='b = 2'))
        await pilot.pause(0.1)
        assert shown(app.st_navstate) == ''
        switch.value = True
        await until(pilot, lambda: shown(app.st_navstate) == 'b = 2')
    run_tui(scenario)


def test_time_stats_are_asked_only_while_they_are_seen(run_tui):
    asked = []

    def poll(stats):
        asked.append(stats.namespace)
        stats.window = 0.02  # And so is how long until the next time.
        return [{'span': '/robot1/planner_node', 'hz': 3.0}]

    async def scenario(app, pilot, robot):
        await until(pilot, lambda: 'planner_node' in shown(app.st_timestats))
        assert set(asked) == {'/robot1'}

        async def asks():
            await pilot.pause(0.1)
            before = len(asked)
            await pilot.pause(0.2)
            return len(asked) > before
        assert await asks()
        switch = app.query_one('#sw_timestats', Switch)
        switch.value = False
        assert not await asks() and shown(app.st_timestats) == ''
        switch.value = True
        assert await asks() and 'planner_node' in shown(app.st_timestats)
        await pilot.press('2')
        assert not await asks()
        await pilot.press('1')
        assert await asks()
    run_tui(scenario, '/robot1', poll)


def test_the_tabs_and_the_components_as_crom_ps_says_them(run_tui, easynav):
    async def scenario(app, pilot, robot):
        easynav('a')
        await until(pilot, lambda: 'a = ' in shown(app.st_navstate))
        for key, page in (('3', 'crom'), ('2', 'commanding'), ('1', 'status'), ('3', 'crom')):
            await pilot.press(key)
            await until(pilot, lambda: app.query_one(f'#page_{page}').display, page)
            others = {'crom', 'commanding', 'status'} - {page}
            assert not any(app.query_one(f'#page_{other}').display for other in others)
        await until(pilot, lambda: '/system_node' in shown(app.page_crom))
        lines = shown(app.page_crom).splitlines()
        assert lines[0].startswith('COMPONENT')
        assert any(line.startswith('/system_node') and 'running: 20 Hz' in line for line in lines)
        assert any(line.startswith('/easynav_tui_status_commanding') for line in lines)
    run_tui(scenario)


# ---------- Its end, and what it is made of ----------

def _files_of(pid, shm_dir):
    return [os.path.join(where, name) for where, _, names in os.walk(shm_dir) for name in names
            if str(pid) in name]


def test_closed_it_leaves_nothing_in_the_shared_memory(run_tui, shm_dir):
    async def scenario(app, pilot, robot):
        out = robot.connect_out('std_msgs/msg/String', 'easynav_navstate')
        await until(pilot, lambda: out.readers == 1)
        out.close()
    run_tui(scenario)
    assert _files_of(os.getpid(), f'{shm_dir}/endpoints') == []
    view = crom.system_view('ps')
    assert view['nodes'] == []


@pytest.mark.parametrize('stop', ['q', signal.SIGTERM, signal.SIGINT])
def test_the_program_ends_in_order_and_leaves_nothing(shm_dir, stop):
    import pty
    import select
    pid, terminal = pty.fork()
    if pid == 0:
        os.environ['TERM'] = 'xterm-256color'
        os.execv(sys.executable, [
            sys.executable, '-c', 'from easynav_tools.tui.app import run_app; run_app()'])
    said, end, asked, status = b'', time.monotonic() + 20.0, False, None
    try:
        while status is None and time.monotonic() < end:
            if select.select([terminal], [], [], 0.05)[0]:
                try:
                    said += os.read(terminal, 65536)
                except OSError:
                    pass
            if not asked and b'EasyNav is not running' in said:
                asked = True
                os.write(terminal, b'q') if stop == 'q' else os.kill(pid, stop)
            done, code = os.waitpid(pid, os.WNOHANG)
            status = code if done else None
    finally:
        if status is None:
            os.kill(pid, signal.SIGKILL)
            os.waitpid(pid, 0)
        os.close(terminal)
    assert status == 0, said[-500:]
    assert b'Traceback' not in said
    assert b'\x1b[?1049l' in said, 'the terminal is given back'
    assert _files_of(pid, shm_dir) == []


def _python(code, **env):
    return subprocess.run(
        [sys.executable, '-c', textwrap.dedent(code)], capture_output=True, text=True,
        timeout=30, env=os.environ | env)


def test_the_tui_has_nothing_of_ros_2_in_it(shm_dir):
    done = _python("""
        import sys
        from easynav_tools.tui.app import EasyNavTabbedApp
        EasyNavTabbedApp([])
        print([m for m in sys.modules if m.split('.')[0] in (
            'rclpy', 'rosidl_runtime_py', 'rosidl_parser', 'zenoh', 'std_msgs', 'ros2cli')])
        """)
    assert done.stdout.strip() == '[]', done.stderr


def test_without_crom_it_says_so_in_one_line():
    done = _python("""
        import sys
        sys.modules['crom'] = None
        from easynav_tools.tui.app import run_app
        run_app()
        """)
    assert done.returncode == 1 and done.stdout == ''
    assert done.stderr.startswith('tui: CROM is needed') and len(done.stderr.splitlines()) == 1
