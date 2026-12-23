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

"""Every test runs in a domain and a shared memory of its own: never in the user's."""

import os
import shutil

import pytest

SHM_DIR = f'/dev/shm/easynav-tools-test-{os.getpid()}'

# Before anything of ROS 2 or CROM starts.
os.environ.update(
    ROS_DOMAIN_ID=str(100 + os.getpid() % 100), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
    CROM_SHM_DIR=SHM_DIR, CROM_AUTOSTART='0', CROM_SECURITY_DIR=f'{SHM_DIR}/no-security')


@pytest.fixture
def shm_dir():
    """Give the shared memory of one test: empty, and gone after it."""
    shutil.rmtree(SHM_DIR, ignore_errors=True)
    os.mkdir(SHM_DIR, 0o700)
    yield SHM_DIR
    shutil.rmtree(SHM_DIR, ignore_errors=True)
