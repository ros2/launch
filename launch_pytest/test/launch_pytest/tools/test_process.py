# Copyright 2021 Open Source Robotics Foundation, Inc.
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

import launch
import launch_pytest
from launch_pytest import tools

import pytest

PYTHON_SCRIPT = """\
import sys
import time

print('hello')
print('world', file=sys.stderr)
time.sleep(5)
"""


@pytest.fixture
def dut():
    return launch.actions.ExecuteProcess(
        cmd=[sys.executable, '-c', PYTHON_SCRIPT],
        cached_output=True,
        output='screen'
    )


@launch_pytest.fixture
def launch_description(dut):
    return launch.LaunchDescription([
        dut,
    ])


@pytest.mark.launch(fixture=launch_description)
async def test_async_process_tools(dut, launch_context):
    assert await tools.wait_for_start(launch_context, dut, timeout=10)

    def check_output(output):
        assert output.splitlines() == ['hello']
    await tools.assert_output(
        launch_context, dut, check_output, timeout=10)

    def check_stderr(err):
        assert err.splitlines() == ['world']
    await tools.assert_stderr(
        launch_context, dut, check_stderr, timeout=10)
    assert await tools.wait_for_exit(launch_context, dut, timeout=10)


@pytest.mark.launch(fixture=launch_description)
def test_sync_process_tools(dut, launch_context):
    tools.wait_for_start_sync(launch_context, dut, timeout=10)

    def check_output(output):
        assert output.splitlines() == ['hello']
    tools.assert_output_sync(
        launch_context, dut, check_output, timeout=10)

    def check_stderr(err):
        assert err.splitlines() == ['world']
    tools.assert_stderr_sync(
        launch_context, dut, check_stderr, timeout=10)
    assert tools.wait_for_exit_sync(launch_context, dut, timeout=10)


DELAYED_SCRIPT = """\
import sys
import time

time.sleep(1)
print('hello', flush=True)
print('world', file=sys.stderr, flush=True)
"""


@pytest.fixture
def delayed_dut():
    return launch.actions.ExecuteProcess(
        cmd=[sys.executable, '-c', DELAYED_SCRIPT],
        cached_output=True,
    )


@launch_pytest.fixture
def delayed_launch_description(delayed_dut):
    return launch.LaunchDescription([
        delayed_dut,
    ])


@pytest.mark.launch(fixture=delayed_launch_description)
async def test_async_tools_without_timeout(delayed_dut, launch_context):
    assert await tools.wait_for_output(
        launch_context, delayed_dut, lambda output: 'hello' in output)
    assert await tools.wait_for_stderr(
        launch_context, delayed_dut, lambda err: 'world' in err)
    await tools.assert_output(
        launch_context, delayed_dut, lambda output: 'hello' in output)
    await tools.assert_stderr(
        launch_context, delayed_dut, lambda err: 'world' in err)


@pytest.mark.launch(fixture=delayed_launch_description)
def test_sync_tools_without_timeout(delayed_dut, launch_context):
    assert tools.wait_for_output_sync(
        launch_context, delayed_dut, lambda output: 'hello' in output)
    assert tools.wait_for_stderr_sync(
        launch_context, delayed_dut, lambda err: 'world' in err)
    tools.assert_output_sync(
        launch_context, delayed_dut, lambda output: 'hello' in output)
    tools.assert_stderr_sync(
        launch_context, delayed_dut, lambda err: 'world' in err)


@pytest.mark.launch(fixture=launch_description)
async def test_async_assert_tools_fail_when_validate_returns_false(dut, launch_context):
    with pytest.raises(AssertionError):
        await tools.assert_output(
            launch_context, dut, lambda output: 'never printed' in output, timeout=1)
    with pytest.raises(AssertionError):
        await tools.assert_stderr(
            launch_context, dut, lambda err: 'never printed' in err, timeout=1)


@pytest.mark.launch(fixture=launch_description)
def test_sync_assert_tools_fail_when_validate_returns_false(dut, launch_context):
    with pytest.raises(AssertionError):
        tools.assert_output_sync(
            launch_context, dut, lambda output: 'never printed' in output, timeout=1)
    with pytest.raises(AssertionError):
        tools.assert_stderr_sync(
            launch_context, dut, lambda err: 'never printed' in err, timeout=1)


@pytest.mark.launch(fixture=delayed_launch_description)
async def test_async_wait_for_start_and_exit_after_they_happened(delayed_dut, launch_context):
    assert await tools.wait_for_exit(launch_context, delayed_dut, timeout=10)
    # Both already happened, so they must return True right away.
    assert await tools.wait_for_start(launch_context, delayed_dut, timeout=1)
    assert await tools.wait_for_exit(launch_context, delayed_dut, timeout=1)


@pytest.mark.launch(fixture=delayed_launch_description)
def test_sync_wait_for_start_and_exit_after_they_happened(delayed_dut, launch_context):
    assert tools.wait_for_exit_sync(launch_context, delayed_dut, timeout=10)
    # Both already happened, so they must return True right away.
    assert tools.wait_for_start_sync(launch_context, delayed_dut, timeout=1)
    assert tools.wait_for_exit_sync(launch_context, delayed_dut, timeout=1)
