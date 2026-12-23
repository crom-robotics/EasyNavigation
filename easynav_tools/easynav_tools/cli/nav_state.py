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

from ..controller.processors import NavStateProcessor
from ..controller.ros_controllers import subscribe


class NavStateVerb(VerbExtension):
    """Print NavState for a given duration."""

    def add_arguments(self, parser, cli_name):
        add_arguments(parser)
        parser.add_argument('--duration', type=float, default=5000.0, help='Seconds to run')

    @staticmethod
    def show(text: str | None) -> None:
        # As it is: the values name frames in brackets, which are not markup.
        sys.stdout.write('\033[1;1H\033[J')
        sys.stdout.write('EasyNav NavState:\n\n')
        sys.stdout.write(NavStateProcessor.render(text))
        sys.stdout.flush()

    def navstate_callback(self, msg):
        self.show(NavStateProcessor.msg2text(msg))

    def main(self, *, args):
        with NodeStrategy(args) as node:
            navstate_sub = None
            try:
                navstate_sub = subscribe(node, NavStateProcessor, self.navstate_callback)
                # Until EasyNav writes: said, not a blank screen.
                self.show(None)

                t_end = time.time() + args.duration
                while time.time() < t_end:
                    rclpy.spin_once(node, timeout_sec=0.1)

            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                # No reader left: EasyNav stops making the text.
                if navstate_sub is not None:
                    node.destroy_subscription(navstate_sub)
                sys.stdout.write('\n')
                sys.stdout.flush()
            return 0
