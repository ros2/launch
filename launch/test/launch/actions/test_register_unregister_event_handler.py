# Copyright 2018 Open Source Robotics Foundation, Inc.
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

"""Tests for the RegisterEventHandler and UnregisterEventHandler action classes."""

from launch import Action
from launch import Event
from launch import EventHandler
from launch import LaunchContext
from launch import LaunchDescription
from launch import LaunchService
from launch.actions import EmitEvent
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.actions import SetLaunchConfiguration
from launch.actions import UnregisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

import pytest


def test_register_event_handler_constructor():
    """Test the constructor for the RegisterEventHandler action class."""
    event_handler = EventHandler(matcher=lambda: True)
    register_event_handler_action = RegisterEventHandler(event_handler)
    assert event_handler == register_event_handler_action.event_handler


def test_register_unregister_event_handler_execute():
    """
    Test the execute method.

    Tests both the RegisterEventHandler and UnregisterEventHandler action classes.
    """
    launch_context = LaunchContext()
    event_handler = EventHandler(matcher=lambda: True)

    # Register event handler
    register_event_handler_action = RegisterEventHandler(event_handler)
    register_event_handler_action.execute(launch_context)

    # Unregister the same event handler
    unregister_event_handler_action = UnregisterEventHandler(event_handler)
    unregister_event_handler_action.execute(launch_context)

    # Expect ValueError when trying to unregister the event handler a second time
    with pytest.raises(ValueError):
        unregister_event_handler_action.execute(launch_context)


def test_unregister_event_handler_constructor():
    """Test the constructor for the UnregisterEventHandler action class."""
    event_handler = EventHandler(matcher=lambda: True)
    unregister_event_handler_action = UnregisterEventHandler(event_handler)
    assert event_handler == unregister_event_handler_action.event_handler


def test_register_event_handler_description():
    """Test that describe_sub_entities and describe_conditional_sub_entities methods behave."""
    action = Action()
    action2 = Action()  # Sanity Check - not part of the event handler
    event_handler = EventHandler(
        matcher=lambda: True,
        entities=[action]
    )
    action_under_test = RegisterEventHandler(event_handler)
    assert action_under_test.describe_sub_entities() == []

    # There should be a single condition described
    assert len(action_under_test.describe_conditional_sub_entities()) == 1

    # Get the condition tuple of (Text, [LaunchDescriptionEntity])
    condition = action_under_test.describe_conditional_sub_entities()[0]
    assert condition[1] != []
    assert action in condition[1]
    assert action2 not in condition[1]


class _ScopeTestEvent(Event):
    name = 'launch.test.ScopeTestEvent'


def _scope_test_handler(entities):
    return EventHandler(
        matcher=lambda event: isinstance(event, _ScopeTestEvent),
        entities=entities,
    )


def _run(launch_description):
    launch_service = LaunchService()
    launch_service.include_launch_description(launch_description)
    assert 0 == launch_service.run()
    return launch_service


def test_register_event_handler_keeps_scoped_launch_configurations():
    """Test that a handler sees the launch configurations of the scope it was registered in."""
    seen = []

    def record(context):
        seen.append(LaunchConfiguration('scoped_config').perform(context))

    launch_service = _run(LaunchDescription([
        GroupAction([
            SetLaunchConfiguration('scoped_config', 'inside'),
            RegisterEventHandler(_scope_test_handler([OpaqueFunction(function=record)])),
        ]),
        # The group has been left by now, so 'scoped_config' is not set anymore.
        EmitEvent(event=_ScopeTestEvent()),
    ]))

    assert ['inside'] == seen
    assert 'scoped_config' not in launch_service.context.launch_configurations


def test_register_event_handler_keeps_launch_file_locals(tmp_path):
    """Test that ThisLaunchFileDir works in a handler registered by an included launch file."""
    launch_file = tmp_path / 'included.launch.py'
    launch_file.write_text(
        'import pathlib\n'
        '\n'
        'from launch import EventHandler\n'
        'from launch import LaunchDescription\n'
        'from launch.actions import OpaqueFunction\n'
        'from launch.actions import RegisterEventHandler\n'
        'from launch.substitutions import ThisLaunchFileDir\n'
        '\n'
        '\n'
        'def record(context):\n'
        '    directory = ThisLaunchFileDir().perform(context)\n'
        "    pathlib.Path(directory, 'seen.txt').write_text(directory)\n"
        '\n'
        '\n'
        'def generate_launch_description():\n'
        '    return LaunchDescription([RegisterEventHandler(EventHandler(\n'
        f"        matcher=lambda event: event.name == '{_ScopeTestEvent.name}',\n"
        '        entities=[OpaqueFunction(function=record)],\n'
        '    ))])\n'
    )

    _run(LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file))),
        # The included launch file has been left by now.
        EmitEvent(event=_ScopeTestEvent()),
    ]))

    assert str(tmp_path) == (tmp_path / 'seen.txt').read_text()


def test_register_event_handler_changes_do_not_persist():
    """Test that entities of a handler cannot change the scope that emitted the event."""
    seen = []

    def record(context):
        seen.append(dict(context.launch_configurations))
        seen.append(context.environment.get('LAUNCH_TEST_HANDLER_SCOPE'))

    launch_service = _run(LaunchDescription([
        SetLaunchConfiguration('config', 'at_registration'),
        RegisterEventHandler(_scope_test_handler([
            OpaqueFunction(function=record),
            SetLaunchConfiguration('set_by_handler', 'value'),
            SetEnvironmentVariable('LAUNCH_TEST_HANDLER_SCOPE', 'set_by_handler'),
        ])),
        SetLaunchConfiguration('config', 'after_registration'),
        SetLaunchConfiguration('later_config', 'value'),
        EmitEvent(event=_ScopeTestEvent()),
    ]))

    # The handler ran with the state captured when it was registered.
    assert [{'config': 'at_registration'}, None] == seen
    # Afterwards the state of the emitting scope is back, without the handler's changes.
    assert {'config': 'after_registration', 'later_config': 'value'} == \
        launch_service.context.launch_configurations
    assert 'LAUNCH_TEST_HANDLER_SCOPE' not in launch_service.context.environment


def test_event_handler_registered_on_context_uses_current_scope():
    """Test that handlers registered directly on the context keep running in the live scope."""
    seen = []

    def register(context):
        context.register_event_handler(_scope_test_handler([
            OpaqueFunction(function=lambda context: seen.append(
                dict(context.launch_configurations))),
            SetLaunchConfiguration('set_by_handler', 'value'),
        ]))

    launch_service = _run(LaunchDescription([
        OpaqueFunction(function=register),
        SetLaunchConfiguration('config', 'after_registration'),
        EmitEvent(event=_ScopeTestEvent()),
    ]))

    assert [{'config': 'after_registration'}] == seen
    assert 'value' == launch_service.context.launch_configurations['set_by_handler']


def test_unregister_event_handler_drops_captured_scope():
    """Test that the captured scope does not outlive the registration of the handler."""
    launch_context = LaunchContext()
    event_handler = EventHandler(matcher=lambda: True)

    RegisterEventHandler(event_handler).execute(launch_context)
    assert event_handler in launch_context._event_handler_scopes

    UnregisterEventHandler(event_handler).execute(launch_context)
    assert event_handler not in launch_context._event_handler_scopes
