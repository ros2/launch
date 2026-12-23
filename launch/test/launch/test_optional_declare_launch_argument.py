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

"""Tests for the OptionalDeclareLaunchArgument action."""

from launch import LaunchContext
from launch import LaunchDescription
from launch import LaunchDescriptionSource
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OptionalDeclareLaunchArgument

import pytest


def test_optional_declare_launch_argument_is_marked_optional():
    assert OptionalDeclareLaunchArgument('foo').is_optional
    assert not DeclareLaunchArgument('foo').is_optional


def test_optional_declare_launch_argument_may_be_omitted():
    context = LaunchContext()
    OptionalDeclareLaunchArgument('foo').execute(context)
    assert 'foo' not in context.launch_configurations


def test_optional_declare_launch_argument_keeps_provided_value():
    context = LaunchContext()
    context.launch_configurations['foo'] = 'provided'
    OptionalDeclareLaunchArgument('foo').execute(context)
    assert context.launch_configurations['foo'] == 'provided'


def test_optional_declare_launch_argument_uses_default_value():
    context = LaunchContext()
    OptionalDeclareLaunchArgument('foo', default_value='default').execute(context)
    assert context.launch_configurations['foo'] == 'default'


def test_optional_declare_launch_argument_checks_choices():
    context = LaunchContext()
    context.launch_configurations['foo'] = 'invalid'
    with pytest.raises(RuntimeError, match='not valid'):
        OptionalDeclareLaunchArgument('foo', choices=['valid']).execute(context)


def test_include_does_not_require_optional_argument():
    included = LaunchDescription([OptionalDeclareLaunchArgument('foo')])
    include = IncludeLaunchDescription(LaunchDescriptionSource(included))
    include.execute(LaunchContext())


def test_include_still_requires_regular_argument():
    included = LaunchDescription([DeclareLaunchArgument('foo')])
    include = IncludeLaunchDescription(LaunchDescriptionSource(included))
    with pytest.raises(RuntimeError, match='missing required argument'):
        include.execute(LaunchContext())
