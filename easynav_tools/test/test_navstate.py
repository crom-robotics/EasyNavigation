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

"""The NavState of EasyNav in the tools: processor, verb and TUI panel on a real graph."""

import argparse
import asyncio
from contextlib import contextmanager
import os
import sys
import time

from easynav_tools.cli import nav_state as nav_state_module
from easynav_tools.cli.nav_state import NavStateVerb
from easynav_tools.controller import ros_controllers
from easynav_tools.controller.ros_controllers import NavStateProcessor
import pytest
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Nobody else's EasyNav on this machine is read or written.
NAMESPACE = f'/navstate_test_{os.getpid()}'

TEXT = (
    'goals = Goals 2 in frame [map]:\n'
    '  0: (1.000, 2.000, 0.000)\n'
    '  1: (3.000, 4.000, 1.571)\n'
    'navigation_state = 1\n'
    'points = <easynav::PointPerceptions>\n'
    'robot_pose = Odometry with pose: (x: 1.000, y: 2.000, yaw: 0.500) in [map]\n'
)


def spin_until(node, predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        rclpy.spin_once(node, timeout_sec=0.01)
    return predicate()


@pytest.fixture
def node():
    rclpy.init()
    test_node = Node(f'navstate_tester_{time.monotonic_ns()}', namespace=NAMESPACE)
    try:
        yield test_node
    finally:
        test_node.destroy_node()
        rclpy.shutdown()


# ─────────────────────────────────────────────────────────────────────
# NavStateProcessor
# ─────────────────────────────────────────────────────────────────────

def test_processor_reads_what_is_written_on_easynav_navstate(node):
    seen = []
    processor = NavStateProcessor(node, seen.append)
    pub = node.create_publisher(String, 'easynav_navstate', 10)
    assert pub.topic_name == f'{NAMESPACE}/easynav_navstate'
    assert spin_until(node, lambda: pub.get_subscription_count() == 1)
    pub.publish(String(data=TEXT))
    assert spin_until(node, lambda: processor.text is not None)
    assert processor.text == TEXT
    assert [m.data for m in seen] == [TEXT]


def test_processor_no_publisher_yet(node):
    processor = NavStateProcessor(node, None)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.01)
    assert processor.text is None
    assert NavStateProcessor.render(processor.text) == NavStateProcessor.WAITING
    # EasyNav starts later: it is read from then on.
    pub = node.create_publisher(String, 'easynav_navstate', 10)
    assert spin_until(node, lambda: pub.get_subscription_count() == 1)
    pub.publish(String(data='a = 1\n'))
    assert spin_until(node, lambda: processor.text == 'a = 1\n')


def test_processor_every_text_takes_the_place_of_the_previous(node):
    processor = NavStateProcessor(node, None)
    pub = node.create_publisher(String, 'easynav_navstate', 10)
    assert spin_until(node, lambda: pub.get_subscription_count() == 1)
    long_text = ''.join(f'key_{i:05d} = ' + 'x' * 80 + '\n' for i in range(5000))
    for text in ('', 'a = 1\n', TEXT, long_text, 'frame = [map]\n', ''):
        pub.publish(String(data=text))
        assert spin_until(node, lambda: processor.text == text), text[:40]


def test_processor_only_reads_its_own_namespace(node):
    processor = NavStateProcessor(node, None)
    other = node.create_publisher(String, f'{NAMESPACE}_other/easynav_navstate', 10)
    mine = node.create_publisher(String, 'easynav_navstate', 10)
    assert spin_until(node, lambda: mine.get_subscription_count() == 1)
    assert other.get_subscription_count() == 0
    other.publish(String(data='theirs = 1\n'))
    mine.publish(String(data='mine = 1\n'))
    assert spin_until(node, lambda: processor.text is not None)
    assert processor.text == 'mine = 1\n'


def test_processor_destroyed_is_no_reader_any_more(node):
    # EasyNav writes the text only while somebody reads it.
    processor = NavStateProcessor(node, None)
    pub = node.create_publisher(String, 'easynav_navstate', 10)
    assert spin_until(node, lambda: pub.get_subscription_count() == 1)
    processor.destroy()
    assert spin_until(node, lambda: pub.get_subscription_count() == 0)


# ─────────────────────────────────────────────────────────────────────
# ros2 easynav nav_state
# ─────────────────────────────────────────────────────────────────────

CLEAR = '\033[1;1H\033[J'
HEADER = CLEAR + 'EasyNav NavState:\n\n'


def screens(output: str) -> list:
    """Give what each clearing of the screen showed."""
    return [part.split('\n\n', 1)[1] for part in output.split(CLEAR)[1:]]


@pytest.fixture
def verb_node(node, monkeypatch):
    @contextmanager
    def strategy(args):
        yield node

    monkeypatch.setattr(nav_state_module, 'NodeStrategy', strategy)
    return node


def test_verb_show_prints_the_text_as_it_is(capsys):
    NavStateVerb.show(TEXT)
    out = capsys.readouterr().out
    assert out == HEADER + TEXT.rstrip('\n')
    # Frames in brackets and types in angles are text, not colours to strip.
    assert 'in frame [map]:' in out and '<easynav::PointPerceptions>' in out


def test_verb_show_says_it_waits_or_that_it_is_empty(capsys):
    NavStateVerb.show(None)
    assert capsys.readouterr().out == HEADER + NavStateProcessor.WAITING
    NavStateVerb.show('')
    assert capsys.readouterr().out == HEADER + NavStateProcessor.EMPTY


def test_verb_callback_shows_the_message(capsys):
    NavStateVerb().navstate_callback(String(data='a = [map]\n'))
    assert capsys.readouterr().out == HEADER + 'a = [map]'


def test_verb_takes_a_duration():
    parser = argparse.ArgumentParser()
    NavStateVerb().add_arguments(parser, 'ros2 easynav')
    assert parser.parse_args([]).duration == 5000.0
    assert parser.parse_args(['--duration', '2.5']).duration == 2.5


def test_verb_without_publisher_waits_for_its_duration_and_ends(verb_node, capsys):
    start = time.monotonic()
    assert NavStateVerb().main(args=argparse.Namespace(duration=0.5)) == 0
    elapsed = time.monotonic() - start
    assert 0.5 <= elapsed < 3.0
    out = capsys.readouterr().out
    assert out == HEADER + NavStateProcessor.WAITING + '\n'


def test_verb_prints_every_text_for_its_duration_and_ends(verb_node, capsys):
    pub = verb_node.create_publisher(String, 'easynav_navstate', 10)
    texts = ['a = 1\n', TEXT, '', 'frame = [map]\n']
    pending = list(texts)

    def write():
        # Once the verb reads, as EasyNav does.
        if pending and pub.get_subscription_count() > 0:
            pub.publish(String(data=pending.pop(0)))

    verb_node.create_timer(0.05, write)
    start = time.monotonic()
    assert NavStateVerb().main(args=argparse.Namespace(duration=1.5)) == 0
    elapsed = time.monotonic() - start
    assert 1.5 <= elapsed < 4.0
    out = capsys.readouterr().out
    assert out.endswith('\n')
    shown = screens(out[:-1])
    assert shown == [
        NavStateProcessor.WAITING, 'a = 1', TEXT.rstrip('\n'), NavStateProcessor.EMPTY,
        'frame = [map]']
    # Nobody reads once it ended.
    assert spin_until(verb_node, lambda: pub.get_subscription_count() == 0)


def test_verb_a_zero_duration_ends_at_once(verb_node, capsys):
    start = time.monotonic()
    assert NavStateVerb().main(args=argparse.Namespace(duration=0.0)) == 0
    assert time.monotonic() - start < 1.0
    assert capsys.readouterr().out == HEADER + NavStateProcessor.WAITING + '\n'


def test_verb_ends_when_interrupted(verb_node, capsys, monkeypatch):
    def interrupted(node, timeout_sec=None):
        raise KeyboardInterrupt

    monkeypatch.setattr(nav_state_module.rclpy, 'spin_once', interrupted)
    assert NavStateVerb().main(args=argparse.Namespace(duration=5000.0)) == 0
    assert capsys.readouterr().out.endswith('\n')


# ─────────────────────────────────────────────────────────────────────
# The NavState panel of the TUI
# ─────────────────────────────────────────────────────────────────────

def shown(static) -> str:
    return str(static.content)


async def wait_for(pilot, predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end and not predicate():
        await pilot.pause(0.05)
    return predicate()


def run_tui(monkeypatch, scenario):
    """Run `scenario(app, pilot)` on the TUI without a terminal, in NAMESPACE."""
    from easynav_tools.tui.app import EasyNavTabbedApp
    # No `crom` asked: only the NavState is tested here.
    monkeypatch.setattr(ros_controllers, '_crom_program', lambda: None)
    monkeypatch.setattr(sys, 'argv', ['tui', '--ros-args', '-r', f'__ns:={NAMESPACE}'])

    async def main():
        app = EasyNavTabbedApp()
        try:
            async with app.run_test(size=(160, 50)) as pilot:
                await pilot.pause()
                await scenario(app, pilot)
        finally:
            app._ros_shutdown()

    asyncio.run(main())


def test_tui_panel_says_it_waits_before_the_first_text(monkeypatch):
    async def scenario(app, pilot):
        assert shown(app.st_navstate) == NavStateProcessor.WAITING
        assert 'navstate' in app.subs
        assert app.node.get_namespace() == NAMESPACE

    run_tui(monkeypatch, scenario)


def test_tui_panel_shows_the_text_with_its_brackets(monkeypatch):
    async def scenario(app, pilot):
        app.navstate_callback(String(data=TEXT))
        await pilot.pause()
        text = shown(app.st_navstate)
        assert text == TEXT.rstrip('\n')
        assert 'in frame [map]:' in text and '<easynav::PointPerceptions>' in text
        # What markup would have eaten or choked on.
        odd = 'a = [red]x[/red]\nb = [/]\nc = [b\nd = \\[x] \\\ne = [@click=app.quit]q[/]\n'
        app.navstate_callback(String(data=odd))
        await pilot.pause()
        assert shown(app.st_navstate) == odd.rstrip('\n')

    run_tui(monkeypatch, scenario)


def test_tui_panel_each_text_takes_the_place_of_the_previous(monkeypatch):
    async def scenario(app, pilot):
        many = ''.join(f'key_{i:03d} = {i}\n' for i in range(300))
        long_text = ''.join(f'key_{i:05d} = ' + 'x' * 300 + '\n' for i in range(3000))
        for text in ('a = 1\n', many, long_text, 'b = 2\n'):
            app.navstate_callback(String(data=text))
            await pilot.pause()
            assert shown(app.st_navstate) == text.rstrip('\n'), text[:40]
        app.navstate_callback(String(data=''))
        await pilot.pause()
        assert shown(app.st_navstate) == NavStateProcessor.EMPTY

    run_tui(monkeypatch, scenario)


def test_tui_panel_reads_easynav_navstate_of_its_namespace(monkeypatch):
    async def scenario(app, pilot):
        pub = app.node.create_publisher(String, 'easynav_navstate', 10)
        assert pub.topic_name == f'{NAMESPACE}/easynav_navstate'
        assert await wait_for(pilot, lambda: pub.get_subscription_count() == 1)
        pub.publish(String(data=TEXT))
        assert await wait_for(pilot, lambda: shown(app.st_navstate) == TEXT.rstrip('\n'))
        pub.publish(String(data='a = 1\n'))
        assert await wait_for(pilot, lambda: shown(app.st_navstate) == 'a = 1')

    run_tui(monkeypatch, scenario)


def test_tui_switch_off_stops_reading_and_on_reads_again(monkeypatch):
    from textual.widgets import Switch

    async def scenario(app, pilot):
        pub = app.node.create_publisher(String, 'easynav_navstate', 10)
        assert await wait_for(pilot, lambda: pub.get_subscription_count() == 1)
        pub.publish(String(data='a = 1\n'))
        assert await wait_for(pilot, lambda: shown(app.st_navstate) == 'a = 1')

        switch = app.query_one('#sw_navstate', Switch)
        switch.value = False
        await pilot.pause()
        assert shown(app.st_navstate) == ''
        assert 'navstate' not in app.subs
        # No reader: EasyNav stops making the text.
        assert await wait_for(pilot, lambda: pub.get_subscription_count() == 0)

        switch.value = True
        await pilot.pause()
        # What was last shown comes back until a new text arrives.
        assert shown(app.st_navstate) == 'a = 1'
        assert await wait_for(pilot, lambda: pub.get_subscription_count() == 1)
        pub.publish(String(data='b = 2\n'))
        assert await wait_for(pilot, lambda: shown(app.st_navstate) == 'b = 2')
        assert pub.get_subscription_count() == 1, 'one reader, not one per switching'

    run_tui(monkeypatch, scenario)


def test_tui_text_set_while_off_shows_when_on_again(monkeypatch):
    from textual.widgets import Switch

    async def scenario(app, pilot):
        switch = app.query_one('#sw_navstate', Switch)
        switch.value = False
        await pilot.pause()
        app.set_navstate_text('a = [map]\n')
        await pilot.pause()
        assert shown(app.st_navstate) == ''
        switch.value = True
        await pilot.pause()
        assert shown(app.st_navstate) == 'a = [map]'

    run_tui(monkeypatch, scenario)


def test_tui_the_other_tabs_and_panels_are_still_there(monkeypatch):
    async def scenario(app, pilot):
        assert app.page_crom is not None and app.st_timestats is not None
        for name in ('diagnostics', 'mitigation', 'easynav_control', 'goal_info'):
            assert name in app.subs
        await pilot.press('3')
        await pilot.pause()
        assert app.query_one('#page_crom').display
        await pilot.press('1')
        await pilot.pause()
        assert app.query_one('#page_status').display

    run_tui(monkeypatch, scenario)
