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

"""Tests for the LaunchIntrospector class."""

from launch import Action
from launch import LaunchDescription
from launch import LaunchIntrospector
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.substitutions import LaunchConfiguration


class PlainAction(Action):
    pass


def test_format_launch_description():
    description = LaunchDescription([
        DeclareLaunchArgument('topic', default_value='chatter', description='The topic'),
        DeclareLaunchArgument('rate'),
        ExecuteProcess(cmd=['echo', LaunchConfiguration('topic')]),
        PlainAction(),
    ])
    text = LaunchIntrospector().format_launch_description(description)
    assert 'object at 0x' not in text
    assert text.splitlines() == [
        'LaunchDescription',
        "├── DeclareLaunchArgument(name='topic', default_value='chatter')",
        "├── DeclareLaunchArgument(name='rate')",
        "├── ExecuteProcess(cmd=['echo', LaunchConfig('topic')], cwd=None, env=None, "
        'shell=False)',
        "└── Action('PlainAction')",
    ]
