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

import sys
import time

from rclpy.executors import ExternalShutdownException

from ros2cli.node.strategy import add_arguments
from ros2cli.verb import VerbExtension

from ..controller.ros_controllers import TraceStats


class TimeStatsVerb(VerbExtension):
    """Print Time stats info for a given duration."""

    def add_arguments(self, parser, cli_name):
        add_arguments(parser)
        parser.add_argument('--duration', type=float, default=5000.0, help='Seconds to run')
        parser.add_argument(
            '--namespace', type=str, default='/',
            help='Namespace of the EasyNav instance to show (e.g. "/robot_1"); by default, '
                 'every component of the domain.')
        parser.add_argument(
            '--window', type=float, default=2.0,
            help='Seconds of the trace each figure is made of')

    def main(self, *, args):
        try:
            # What CROM traced of every step and span (crom trace stats).
            stats = TraceStats(namespace=args.namespace, window=args.window)

            t_end = time.time() + args.duration
            while time.time() < t_end:
                rows = stats.poll()
                sys.stdout.write('\033[1;1H\033[J')
                sys.stdout.write('EasyNav Time stats:\n\n')
                sys.stdout.write(TraceStats.rows2text(rows, stats.error))
                sys.stdout.flush()
                time.sleep(1.0)

        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            sys.stdout.write('\n')
            sys.stdout.flush()
        return 0
