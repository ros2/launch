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

"""Check that add_launch_test passes both ARGS and ENV to the test."""

import sys
import unittest

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.substitutions import LaunchConfiguration
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import pytest


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    greeter = ExecuteProcess(
        cmd=[
            sys.executable, '-c',
            'import os, sys; print(os.environ["GREETING"] + ", " + sys.argv[1] + "!")',
            LaunchConfiguration('name'),
        ],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('name'),
        greeter,
        launch_testing.actions.ReadyToTest(),
    ]), {'greeter': greeter}


class TestGreeting(unittest.TestCase):

    def test_greeting(self, proc_output, proc_info, greeter):
        proc_output.assertWaitFor('Hola, Alice!', process=greeter, timeout=10, stream='stdout')
        proc_info.assertWaitForShutdown(process=greeter, timeout=10)


@launch_testing.post_shutdown_test()
class TestGreeterExit(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
