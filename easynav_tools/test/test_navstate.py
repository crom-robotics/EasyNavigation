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

"""The NavState of EasyNav in ROS 2: its subscription and its verb on a real graph."""

import argparse
from contextlib import contextmanager
import os
import time

from easynav_tools.cli import nav_state as nav_state_module
from easynav_tools.cli.nav_state import NavStateVerb
from easynav_tools.controller import processors
from easynav_tools.controller.processors import NavStateProcessor
from easynav_tools.controller.ros_controllers import subscribe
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
# subscribe: a processor on ROS 2
# ─────────────────────────────────────────────────────────────────────

def test_subscribed_reads_its_topic_in_its_namespace_until_destroyed(node):
    seen = []
    subscription = subscribe(node, NavStateProcessor, lambda msg: seen.append(msg.data))
    mine = node.create_publisher(String, 'easynav_navstate', 10)
    other = node.create_publisher(String, f'{NAMESPACE}_other/easynav_navstate', 10)
    assert mine.topic_name == f'{NAMESPACE}/easynav_navstate'
    assert spin_until(node, lambda: mine.get_subscription_count() == 1)
    assert other.get_subscription_count() == 0
    other.publish(String(data='theirs = 1\n'))
    long_text = ''.join(f'key_{i:05d} = ' + 'x' * 80 + '\n' for i in range(5000))
    for text in ('', 'a = 1\n', TEXT, long_text, ''):
        seen.clear()
        mine.publish(String(data=text))
        assert spin_until(node, lambda: seen), text[:40]
        assert seen == [text]
    # EasyNav writes the text only while somebody reads it.
    node.destroy_subscription(subscription)
    assert spin_until(node, lambda: mine.get_subscription_count() == 0)


@pytest.mark.parametrize('processor', [
    processors.DiagnosticsProcessor, processors.EasyNavControlProcessor,
    processors.GoalManagerInfoProcessor, processors.MitigationProcessor,
    processors.NavStateProcessor, processors.TwistProcessor, processors.TwistStampedProcessor])
def test_every_processor_can_be_subscribed(node, processor):
    subscription = subscribe(node, processor, lambda msg: None)
    assert subscription.topic_name == f'{NAMESPACE}/{processor.TOPIC}'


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
