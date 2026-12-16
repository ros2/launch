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

"""Test parsing a `Shutdown` action."""

import io
import textwrap

from launch import LaunchContext
from launch.actions import Shutdown
from launch.events import Shutdown as ShutdownEvent

from parser_no_extensions import load_no_extensions


def test_shutdown_reason():
    xml_file = \
        """\
        <launch>
            <shutdown reason="stopped by $(var who)" />
        </launch>
        """
    xml_file = textwrap.dedent(xml_file)
    root_entity, parser = load_no_extensions(io.StringIO(xml_file))
    launch_description = parser.parse_description(root_entity)
    shutdown = launch_description.entities[0]
    assert isinstance(shutdown, Shutdown)

    context = LaunchContext()
    context.launch_configurations['who'] = 'the test'
    shutdown.visit(context)
    event = context._event_queue.get_nowait()
    assert isinstance(event, ShutdownEvent)
    assert event.reason == 'stopped by the test'
