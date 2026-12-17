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

"""Tests for the LaunchService class."""

import asyncio
import queue
import signal
import threading

from launch import LaunchDescription
from launch import LaunchService
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.events import ExecutionComplete

import osrf_pycommon
import pytest


def test_launch_service_constructors():
    """Test the constructors for LaunchService class."""
    # When no name is provided for log file
    ls = LaunchService()
    assert ls._log_file_name == 'launch.log'
    assert ls._logger_name == 'launch'
    # WHen log file name is provided without .log
    ls = LaunchService(log_file_name='custom_logger')
    assert ls._log_file_name == 'custom_logger.log'
    assert ls._logger_name == 'custom_logger'
    # When log file name is provided with .log
    ls = LaunchService(log_file_name='custom_logger.log')
    assert ls._log_file_name == 'custom_logger.log'
    assert ls._logger_name == 'custom_logger'
    LaunchService(debug=True)
    LaunchService(debug=False)


@pytest.mark.parametrize('run_async', [False, True])
@pytest.mark.parametrize('custom_handler', [False, True])
@pytest.mark.timeout(10)
def test_launch_service_sigint_during_startup(run_async, custom_handler):
    """SIGINT during startup should queue shutdown without interrupting the action."""
    callbacks = []

    def on_signal(signum, frame):
        callbacks.append('custom handler')

    def raise_sigint(context):
        try:
            signal.raise_signal(signal.SIGINT)
        except KeyboardInterrupt:
            callbacks.append('interrupted')
        callbacks.append('startup action finished')

    def on_shutdown(event, context):
        assert event.due_to_sigint
        callbacks.append('shutdown')

    handler = on_signal if custom_handler else signal.default_int_handler
    original_handler = signal.signal(signal.SIGINT, handler)
    try:
        ls = LaunchService()
        ls.include_launch_description(LaunchDescription([
            RegisterEventHandler(OnShutdown(on_shutdown=on_shutdown)),
            OpaqueFunction(function=raise_sigint),
        ]))
        if run_async:
            loop = osrf_pycommon.process_utils.get_loop()
            assert loop.run_until_complete(ls.run_async(shutdown_when_idle=False)) == 0
        else:
            assert ls.run(shutdown_when_idle=False) == 0
        assert signal.getsignal(signal.SIGINT) is handler
    finally:
        signal.signal(signal.SIGINT, original_handler)

    expected = ['custom handler'] if custom_handler else []
    assert callbacks == expected + ['startup action finished', 'shutdown']


def test_launch_service_emit_event():
    """
    Test the emitting of events in the LaunchService class.

    Also covers basic tests for include_launch_description(), run(), and
    shutdown().
    """
    ls = LaunchService(debug=True)

    assert ls._LaunchService__context._event_queue.qsize() == 0

    from launch.actions import OpaqueFunction
    from launch.actions import RegisterEventHandler
    from launch.event_handler import EventHandler

    handled_events = queue.Queue()
    ld = LaunchDescription([
        RegisterEventHandler(EventHandler(
            matcher=lambda event: not isinstance(event, ExecutionComplete),
            entities=OpaqueFunction(
                function=lambda context: handled_events.put(context.locals.event),
            ),
        ))
    ])
    ls.include_launch_description(ld)
    assert ls._LaunchService__context._event_queue.qsize() == 1

    class MockEvent:
        name = 'Event'

    ls.emit_event(MockEvent())
    assert ls._LaunchService__context._event_queue.qsize() == 2
    assert handled_events.qsize() == 0

    # Spin up a background thread for testing purposes.
    def perform_test_sequence():
        # First event (after including description of event handler).
        handled_events.get(block=True, timeout=5.0)
        # Emit and then check for a second event.
        ls.emit_event(MockEvent())
        handled_events.get(block=True, timeout=5.0)
        # Shutdown (generates a third event).
        ls.shutdown()

    t = threading.Thread(target=perform_test_sequence)
    t.start()

    # Run the launch service.
    assert ls.run(shutdown_when_idle=False) == 0

    # Join background thread if still running.
    t.join()

    # Check that the shutdown event was handled.
    handled_events.get(block=False)

    assert handled_events.qsize() == 0
    ls.emit_event(MockEvent())
    assert handled_events.qsize() == 0

    assert ls.run(shutdown_when_idle=True) == 0
    # Check that the mock and shutdown events were handled.
    assert handled_events.qsize() == 2
    handled_events.get(block=False)
    handled_events.get(block=False)

    loop = osrf_pycommon.process_utils.get_loop()
    assert loop.run_until_complete(ls.run_async(shutdown_when_idle=True)) == 0
    # Check that the shutdown events was handled.
    assert handled_events.qsize() == 1
    handled_events.get(block=False)


def test_launch_service_shutdown_wakes_on_background_task():
    """
    Test that run() returns when a background task finishes after shutdown.

    The LaunchService waits for other tasks on its loop before it is idle, but nothing
    such a task does reaches the LaunchService, so its finishing must wake the loop.
    """
    from launch.actions import OpaqueFunction
    from launch.actions import Shutdown

    def start_background_task(context):
        context.asyncio_loop.create_task(asyncio.sleep(0.5))
        return [Shutdown()]

    ls = LaunchService()
    ls.include_launch_description(LaunchDescription([
        OpaqueFunction(function=start_background_task),
    ]))

    # Without the wakeup, run() only returns when something else wakes the loop, so emit
    # an event after a while to keep the test from hanging.
    watchdog_fired = threading.Event()

    class WatchdogEvent:
        name = 'WatchdogEvent'

    def watchdog():
        watchdog_fired.set()
        ls.emit_event(WatchdogEvent())

    timer = threading.Timer(10.0, watchdog)
    timer.start()
    try:
        assert ls.run() == 0
    finally:
        timer.cancel()
    assert not watchdog_fired.is_set(), 'run() did not return until woken by the watchdog'
