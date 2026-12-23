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

"""What the verbs of `ros2 easynav` read from ROS 2."""

from rosidl_runtime_py.utilities import get_message


def subscribe(node, processor, callback):
    """Subscribe `node` to the topic of `processor`: `callback(msg)` for each message."""
    return node.create_subscription(
        get_message(processor.TYPE), processor.TOPIC, callback, 10)
