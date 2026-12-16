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

import asyncio
import contextlib
import threading
import time

from launch import event_handlers


@contextlib.contextmanager
def register_event_handler(context, event_handler):
    # Code to acquire resource, e.g.:
    try:
        yield context.register_event_handler(event_handler, append=True)
    finally:
        context.unregister_event_handler(event_handler)


def _remaining(start, timeout):
    if timeout is None:
        return None
    return max(0.0, start + timeout - time.time())


async def _wait_for_event(
    launch_context, execute_process_action, get_launch_event_handler, timeout=None,
    already_happened=None
):
    pyevent = asyncio.Event()
    event_handler = get_launch_event_handler(execute_process_action, pyevent)
    with register_event_handler(launch_context, event_handler):
        if already_happened is not None and already_happened(execute_process_action):
            return True
        try:
            await asyncio.wait_for(pyevent.wait(), timeout)
        except asyncio.TimeoutError:
            return False
    return True


async def _wait_for_event_with_condition(
    launch_context, execute_process_action, get_launch_event_handler, condition, timeout=None
):
    pyevent = asyncio.Event()
    event_handler = get_launch_event_handler(execute_process_action, pyevent)
    with register_event_handler(launch_context, event_handler):
        cond_value = condition()
        start = time.time()
        now = start
        while not cond_value and (timeout is None or now < start + timeout):
            try:
                await asyncio.wait_for(pyevent.wait(), _remaining(start, timeout))
            except asyncio.TimeoutError:
                break
            pyevent.clear()
            cond_value = condition()
            now = time.time()
    return cond_value


def _wait_for_event_sync(
    launch_context, execute_process_action, get_launch_event_handler, timeout=None,
    already_happened=None
):
    pyevent = threading.Event()
    event_handler = get_launch_event_handler(execute_process_action, pyevent)
    with register_event_handler(launch_context, event_handler):
        if already_happened is not None and already_happened(execute_process_action):
            return True
        return pyevent.wait(timeout)


def _wait_for_event_with_condition_sync(
    launch_context, execute_process_action, get_launch_event_handler, condition, timeout=None
):
    pyevent = threading.Event()
    event_handler = get_launch_event_handler(execute_process_action, pyevent)
    with register_event_handler(launch_context, event_handler):
        cond_value = condition()
        start = time.time()
        now = start
        while not cond_value and (timeout is None or now < start + timeout):
            pyevent.wait(_remaining(start, timeout))
            pyevent.clear()
            cond_value = condition()
            now = time.time()
    return cond_value


def _output_is_valid(validate_output, output):
    try:
        return validate_output(output) is not False
    except AssertionError:
        return False


def _check_output(validate_output, output):
    if validate_output(output) is False:
        raise AssertionError(
            'validate_output returned False for the process output: {!r}'.format(output))


def _get_stdout_event_handler(action, pyevent):
    return event_handlers.OnProcessIO(
        target_action=action, on_stdout=lambda _1: pyevent.set())


async def wait_for_output(
    launch_context, execute_process_action, validate_output, timeout=None
):
    return await _wait_for_event_with_condition(
        launch_context,
        execute_process_action,
        _get_stdout_event_handler,
        lambda: validate_output(execute_process_action.get_stdout()),
        timeout)


async def assert_output(
    launch_context, execute_process_action, validate_output, timeout=None
):
    def condition():
        return _output_is_valid(validate_output, execute_process_action.get_stdout())
    cond_value = await _wait_for_event_with_condition(
        launch_context,
        execute_process_action,
        _get_stdout_event_handler,
        condition,
        timeout)
    if not cond_value:
        _check_output(validate_output, execute_process_action.get_stdout())


def wait_for_output_sync(
    launch_context, execute_process_action, validate_output, timeout=None
):
    return _wait_for_event_with_condition_sync(
        launch_context,
        execute_process_action,
        _get_stdout_event_handler,
        lambda: validate_output(execute_process_action.get_stdout()),
        timeout)


def assert_output_sync(
    launch_context, execute_process_action, validate_output, timeout=None
):
    def condition():
        return _output_is_valid(validate_output, execute_process_action.get_stdout())
    cond_value = _wait_for_event_with_condition_sync(
        launch_context,
        execute_process_action,
        _get_stdout_event_handler,
        condition,
        timeout)
    if not cond_value:
        _check_output(validate_output, execute_process_action.get_stdout())


def _get_stderr_event_handler(action, pyevent):
    return event_handlers.OnProcessIO(
        target_action=action, on_stderr=lambda _1: pyevent.set())


async def wait_for_stderr(
    launch_context, execute_process_action, validate_output, timeout=None
):
    return await _wait_for_event_with_condition(
        launch_context,
        execute_process_action,
        _get_stderr_event_handler,
        lambda: validate_output(execute_process_action.get_stderr()),
        timeout)


async def assert_stderr(
    launch_context, execute_process_action, validate_output, timeout=None
):
    def condition():
        return _output_is_valid(validate_output, execute_process_action.get_stderr())
    cond_value = await _wait_for_event_with_condition(
        launch_context,
        execute_process_action,
        _get_stderr_event_handler,
        condition,
        timeout)
    if not cond_value:
        _check_output(validate_output, execute_process_action.get_stderr())


def wait_for_stderr_sync(
    launch_context, execute_process_action, validate_output, timeout=None
):
    return _wait_for_event_with_condition_sync(
        launch_context,
        execute_process_action,
        _get_stderr_event_handler,
        lambda: validate_output(execute_process_action.get_stderr()),
        timeout)


def assert_stderr_sync(
    launch_context, execute_process_action, validate_output, timeout=None
):
    def condition():
        return _output_is_valid(validate_output, execute_process_action.get_stderr())
    cond_value = _wait_for_event_with_condition_sync(
        launch_context,
        execute_process_action,
        _get_stderr_event_handler,
        condition,
        timeout)
    if not cond_value:
        _check_output(validate_output, execute_process_action.get_stderr())


def _has_started(execute_process_action):
    process_details = execute_process_action.process_details
    return process_details is not None and 'pid' in process_details


def _has_exited(execute_process_action):
    return execute_process_action.return_code is not None


def _get_on_process_start_event_handler(execute_process_action, pyevent):
    return event_handlers.OnProcessStart(
        target_action=execute_process_action, on_start=lambda _1, _2: pyevent.set())


async def wait_for_start(
    launch_context, execute_process_action, timeout=None
):
    return await _wait_for_event(
        launch_context, execute_process_action, _get_on_process_start_event_handler, timeout,
        already_happened=_has_started)


def wait_for_start_sync(
    launch_context, execute_process_action, timeout=None
):
    return _wait_for_event_sync(
        launch_context, execute_process_action, _get_on_process_start_event_handler, timeout,
        already_happened=_has_started)


def _get_on_process_exit_event_handler(execute_process_action, pyevent):
    return event_handlers.OnProcessExit(
        target_action=execute_process_action, on_exit=lambda _1, _2: pyevent.set())


async def wait_for_exit(
    launch_context, execute_process_action, timeout=None
):
    return await _wait_for_event(
        launch_context, execute_process_action, _get_on_process_exit_event_handler, timeout,
        already_happened=_has_exited)


def wait_for_exit_sync(
    launch_context, execute_process_action, timeout=None
):
    return _wait_for_event_sync(
        launch_context, execute_process_action, _get_on_process_exit_event_handler, timeout,
        already_happened=_has_exited)
