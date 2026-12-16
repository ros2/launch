# Copyright 2026 Open Source Robotics Foundation, Inc.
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

"""Tests for the Test action."""

import sys
import time

import launch
from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions
from launch_testing.actions.test import Test as LaunchTestAction


# A process that ignores SIGINT, so it only stops when it gets SIGTERM.
IGNORE_SIGINT = [
    sys.executable, '-c',
    'import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); time.sleep(30)',
]


def _sigterm_timeout(action):
    context = launch.LaunchContext()
    return perform_substitutions(context, action.sigterm_timeout)


def test_kill_timeout_sets_sigterm_timeout():
    assert _sigterm_timeout(LaunchTestAction(cmd=IGNORE_SIGINT, kill_timeout=1.5)) == '1.5'
    assert _sigterm_timeout(LaunchTestAction(cmd=IGNORE_SIGINT)) == '5.0'


def test_sigterm_timeout_has_priority_over_kill_timeout():
    action = LaunchTestAction(
        cmd=IGNORE_SIGINT, kill_timeout=1.5, sigterm_timeout=[TextSubstitution(text='2')])
    assert _sigterm_timeout(action) == '2'


def test_kill_timeout_escalates_to_sigterm():
    test_action = LaunchTestAction(cmd=IGNORE_SIGINT, timeout=0.5, kill_timeout=0.5)
    launch_service = launch.LaunchService()
    launch_service.include_launch_description(launch.LaunchDescription([test_action]))
    start = time.monotonic()
    launch_service.run()
    elapsed = time.monotonic() - start
    # SIGINT at 0.5 s and SIGTERM 0.5 s later, instead of the 5 s default.
    assert elapsed < 4.0
    assert test_action.return_code == -15
