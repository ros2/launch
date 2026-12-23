# Copyright 2019 Open Source Robotics Foundation, Inc.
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

"""Test parsing an executable action."""

import io
from pathlib import Path
import textwrap

from launch import LaunchService
from launch.actions import Shutdown

from parser_no_extensions import load_no_extensions

import pytest


def test_executable():
    """Parse node xml example."""
    xml_file = Path(__file__).parent / 'executable.xml'
    root_entity, parser = load_no_extensions(xml_file)
    ld = parser.parse_description(root_entity)
    executable = ld.entities[0]
    cmd = [i[0].perform(None) for i in executable.cmd]
    assert cmd == ['ls', '-l', '-a', '-s']
    assert executable.cwd[0].perform(None) == '/'
    assert executable.name[0].perform(None) == 'my_ls'
    assert executable.shell is True
    assert executable.emulate_tty is True
    assert executable.capture_output is False
    assert executable.output[0].perform(None) == 'log'
    assert executable.sigkill_timeout[0].perform(None) == '4.0'
    assert executable.sigterm_timeout[0].perform(None) == '7.0'
    key, value = executable.additional_env[0]
    key = key[0].perform(None)
    value = value[0].perform(None)
    assert key == 'var'
    assert value == '1'
    ls = LaunchService()
    ls.include_launch_description(ld)
    assert 0 == ls.run()


def test_executable_wrong_subtag():
    xml_file = \
        """\
        <launch>
            <executable cmd="ls -l -a -s" cwd="/" name="my_ls" shell="true" output="log" launch-prefix="$(env LAUNCH_PREFIX '')">
                <env name="var" value="1"/>
                <whats_this/>
            </executable>
        </launch>
        """  # noqa, line too long
    xml_file = textwrap.dedent(xml_file)
    root_entity, parser = load_no_extensions(io.StringIO(xml_file))
    with pytest.raises(ValueError) as excinfo:
        parser.parse_description(root_entity)
    assert '`executable`' in str(excinfo.value)
    assert 'whats_this' in str(excinfo.value)


@pytest.mark.parametrize(
    'value', ['true', 'false', 'True', 'False', 'yes', 'no', 'on', 'off', '1', '0'])
@pytest.mark.parametrize('attribute', ['shell', 'emulate_tty', 'capture_output'])
def test_executable_accepts_boolean_values(attribute, value):
    """Accept the boolean spellings supported by the XML type converter."""
    xml_file = textwrap.dedent(f"""
        <launch>
            <executable cmd="echo test" {attribute}="{value}" />
        </launch>
    """)
    root_entity, parser = load_no_extensions(io.StringIO(xml_file))
    executable = parser.parse_description(root_entity).entities[0]
    assert getattr(executable, attribute) is (value.lower() in ('true', 'yes', 'on', '1'))


@pytest.mark.parametrize('attribute', ['shell', 'emulate_tty', 'capture_output'])
def test_executable_rejects_arbitrary_boolean_strings(attribute):
    """Reject arbitrary strings for boolean executable attributes."""
    for value in ('', ' ', 'not-a-boolean', '$(var flag)'):
        xml_file = textwrap.dedent(f"""
            <launch>
                <executable cmd="echo test" {attribute}="{value}" />
            </launch>
        """)
        root_entity, parser = load_no_extensions(io.StringIO(xml_file))
        with pytest.raises(TypeError, match=attribute):
            parser.parse_description(root_entity)


def test_executable_on_exit():
    xml_file = \
        """\
        <launch>
            <executable cmd="ls" on_exit="shutdown"/>
        </launch>
        """
    xml_file = textwrap.dedent(xml_file)
    root_entity, parser = load_no_extensions(io.StringIO(xml_file))
    ld = parser.parse_description(root_entity)
    executable = ld.entities[0]
    sub_entities = executable.get_sub_entities()
    assert len(sub_entities) == 1
    assert isinstance(sub_entities[0], Shutdown)


if __name__ == '__main__':
    test_executable()
