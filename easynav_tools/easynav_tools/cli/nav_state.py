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

import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException

from ros2cli.node.strategy import add_arguments, NodeStrategy
from ros2cli.verb import VerbExtension

from ..controller.ros_controllers import StringViewsProcessor


class NavStateVerb(VerbExtension):
    """Print what EasyNav knows (every "<topic>/stringview") for a given duration."""

    def add_arguments(self, parser, cli_name):
        add_arguments(parser)
        parser.add_argument('--duration', type=float, default=5000.0, help='Seconds to run')

    @staticmethod
    def show(texts: dict) -> None:
        # As it is: the texts name frames in brackets, which are not markup.
        sys.stdout.write('\033[1;1H\033[J')
        sys.stdout.write('EasyNav NavState:\n\n')
        sys.stdout.write(StringViewsProcessor.render(texts, markup=False))
        sys.stdout.flush()

    def main(self, *, args):
        with NodeStrategy(args) as node:
            try:
                views = StringViewsProcessor(node, lambda: self.show(views.texts))
                self.show(views.texts)

                t_end = time.time() + args.duration
                next_discovery = 0.0
                while time.time() < t_end:
                    # The views appear as EasyNav configures: looked for once a second.
                    if time.time() >= next_discovery:
                        views.discover()
                        next_discovery = time.time() + 1.0
                    rclpy.spin_once(node, timeout_sec=0.1)

            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                sys.stdout.write('\n')
                sys.stdout.flush()
            return 0
