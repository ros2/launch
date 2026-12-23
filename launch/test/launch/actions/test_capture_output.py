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

"""Tests for capture_output configuration of ExecuteProcess actions."""

import os
import shlex
import subprocess
import sys
import textwrap

from launch import LaunchDescription
from launch import LaunchService
from launch import logging as launch_logging
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessIO

import pytest


def test_capture_output_default():
    """Verify capture_output defaults to True."""
    action = ExecuteProcess(cmd=[sys.executable, '-c', 'pass'])
    assert action.capture_output is True


def test_capture_output_false_rejects_cached_output():
    """Reject cached_output=True when capture_output=False."""
    with pytest.raises(ValueError, match='cached_output'):
        ExecuteProcess(
            cmd=[sys.executable, '-c', 'pass'],
            capture_output=False,
            cached_output=True,
        )


def test_capture_output_false_get_buffers_raise():
    """Calling get_stdout/get_stderr raises when capture_output=False."""
    action = ExecuteProcess(
        cmd=[sys.executable, '-c', 'pass'],
        capture_output=False,
    )
    with pytest.raises(RuntimeError):
        action.get_stdout()
    with pytest.raises(RuntimeError):
        action.get_stderr()


@pytest.mark.parametrize('use_shell', [False, True])
def test_capture_output_false_inherits_stdio(use_shell):
    """Subprocess stdout/stderr are inherited directly without pipe capture."""
    child_code = "import sys; print('RAW_OUT'); print('RAW_ERR', file=sys.stderr)"
    if use_shell:
        cmd = [f'{shlex.quote(sys.executable)} -c {shlex.quote(child_code)}']
    else:
        cmd = [sys.executable, '-c', child_code]

    script = textwrap.dedent(f"""
        from launch import LaunchDescription
        from launch import LaunchService
        from launch.actions import ExecuteProcess
        from launch.actions import RegisterEventHandler
        from launch.event_handlers import OnProcessExit
        from launch.event_handlers import OnProcessIO

        stdout_events = []
        stderr_events = []
        exit_codes = []

        proc = ExecuteProcess(
            cmd={cmd!r},
            name='raw_proc',
            shell={use_shell!r},
            capture_output=False,
        )
        ld = LaunchDescription([
            RegisterEventHandler(
                OnProcessIO(
                    target_action=proc,
                    on_stdout=lambda event: stdout_events.append(event.text),
                    on_stderr=lambda event: stderr_events.append(event.text),
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=proc,
                    on_exit=lambda event, context: exit_codes.append(event.returncode),
                )
            ),
            proc,
        ])
        ls = LaunchService()
        ls.include_launch_description(ld)
        rc = ls.run()
        assert rc == 0, f'LaunchService returned {{rc}}'
        assert exit_codes == [0], f'Expected exit code [0], got {{exit_codes}}'
        assert stdout_events == [], f'Unexpected stdout events: {{stdout_events}}'
        assert stderr_events == [], f'Unexpected stderr events: {{stderr_events}}'
    """)
    result = subprocess.run(
        [sys.executable, '-c', script],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert 'RAW_OUT' in result.stdout
    assert '[raw_proc] RAW_OUT' not in result.stdout
    assert 'RAW_ERR' in result.stderr
    assert '[raw_proc] RAW_ERR' not in result.stderr


def test_capture_output_false_ignores_emulate_tty():
    """emulate_tty is ignored with a warning when capture_output=False."""
    script = textwrap.dedent(f"""
        import sys
        from launch import LaunchDescription
        from launch import LaunchService
        from launch.actions import ExecuteProcess
        from launch.actions import RegisterEventHandler
        from launch.actions import SetLaunchConfiguration
        from launch.event_handlers import OnProcessExit
        from launch.event_handlers import OnProcessIO

        exit_codes = []
        stdout_events = []

        proc = ExecuteProcess(
            cmd=[{sys.executable!r}, '-c', 'import sys; sys.exit(0)'],
            capture_output=False,
            emulate_tty=True,
        )
        ld = LaunchDescription([
            SetLaunchConfiguration('emulate_tty', 'true'),
            RegisterEventHandler(
                OnProcessIO(
                    target_action=proc,
                    on_stdout=lambda event: stdout_events.append(event.text),
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=proc,
                    on_exit=lambda event, context: exit_codes.append(event.returncode),
                )
            ),
            proc,
        ])
        ls = LaunchService()
        ls.include_launch_description(ld)
        assert ls.run() == 0
        assert exit_codes == [0]
        assert stdout_events == []
    """)
    result = subprocess.run(
        [sys.executable, '-c', script],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert 'emulate_tty is ignored when capture_output is False' in result.stdout


def test_capture_output_false_does_not_allocate_pty():
    """Child stdout is not turned into a PTY when capture_output=False and emulate_tty=True."""
    script = textwrap.dedent(f"""
        import sys
        from launch import LaunchDescription
        from launch import LaunchService
        from launch.actions import ExecuteProcess
        from launch.event_handlers import OnProcessExit
        from launch.actions import RegisterEventHandler

        exit_codes = []
        proc = ExecuteProcess(
            cmd=[{sys.executable!r}, '-c', 'import sys; sys.exit(int(sys.stdout.isatty()))'],
            capture_output=False,
            emulate_tty=True,
        )
        ld = LaunchDescription([
            RegisterEventHandler(
                OnProcessExit(
                    target_action=proc,
                    on_exit=lambda event, context: exit_codes.append(event.returncode),
                )
            ),
            proc,
        ])
        ls = LaunchService()
        ls.include_launch_description(ld)
        assert ls.run() == 0
        assert exit_codes == [0], f'Expected non-tty exit code 0, got {{exit_codes}}'
    """)
    result = subprocess.run(
        [sys.executable, '-c', script],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr


def test_capture_output_false_skips_output_log_files(tmp_path):
    """No per-process output log files are created when capture_output=False."""
    old_log_dir = os.environ.get('ROS_LOG_DIR')
    os.environ['ROS_LOG_DIR'] = str(tmp_path)
    try:
        launch_logging.reset()
        proc = ExecuteProcess(
            cmd=[sys.executable, '-c', "print('hello')"],
            name='no_log_proc',
            output='own_log',
            capture_output=False,
        )
        ld = LaunchDescription([proc])
        ls = LaunchService()
        ls.include_launch_description(ld)
        assert ls.run() == 0
        created = list(tmp_path.rglob('no_log_proc*.log'))
        assert created == []
    finally:
        if old_log_dir is None:
            os.environ.pop('ROS_LOG_DIR', None)
        else:
            os.environ['ROS_LOG_DIR'] = old_log_dir


def test_capture_output_true_emits_io_events():
    """Default capture_output=True still emits ProcessStdout and ProcessStderr events."""
    stdout_events = []
    stderr_events = []

    proc = ExecuteProcess(
        cmd=[
            sys.executable,
            '-c',
            "import sys; print('CAP_OUT'); print('CAP_ERR', file=sys.stderr)",
        ],
        capture_output=True,
    )
    ld = LaunchDescription([
        RegisterEventHandler(
            OnProcessIO(
                target_action=proc,
                on_stdout=lambda event: stdout_events.append(event.text),
                on_stderr=lambda event: stderr_events.append(event.text),
            )
        ),
        proc,
    ])
    ls = LaunchService()
    ls.include_launch_description(ld)
    assert ls.run() == 0
    assert b'CAP_OUT' in b''.join(stdout_events)
    assert b'CAP_ERR' in b''.join(stderr_events)
