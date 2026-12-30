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

import os
import re
import textwrap

import launch.actions
import launch.events
import launch.launch_context
import launch_testing.io_handler
import launch_testing.proc_info_handler

from launch_testing.tools import basic_output_filter
from launch_testing.tools import expect_output
from launch_testing.tools import expected_output_from_file
from launch_testing.tools import ProcessProxy
import pytest


def test_basic_output_filter():
    filter_fn = basic_output_filter(
        filtered_patterns=[r'.*\[listener\].*']
    )

    assert filter_fn('[listener] I heard: foo') == ''

    assert filter_fn('[talker] I said: foo') == '[talker] I said: foo'

    input_content = textwrap.dedent("""\
        [listener] I heard: foo
        [listener] I heard: bar
        [listener] I heard: foobar
    """)
    output_content = ''
    assert filter_fn(input_content) == output_content

    input_content = textwrap.dedent("""\
        [talker] I said: foo
        [listener] I heard: bar
        [listener] I heard: foobar
    """)
    output_content = textwrap.dedent("""\
        [talker] I said: foo
    """)
    assert filter_fn(input_content) == output_content


def test_basic_output_filter_multiline_prefix():
    # A prefix that spans several lines matches as many consecutive output
    # lines, each starting with the corresponding prefix line. An empty prefix
    # line only matches an empty output line.
    filter_fn = basic_output_filter(
        filtered_prefixes=['[banner]\ngoodbye\n']
    )

    banner = textwrap.dedent("""\
        [banner] hello
        goodbye and thanks

    """)

    assert filter_fn(banner) == ''
    assert filter_fn(banner + 'foo\n') == 'foo\n'
    assert filter_fn('foo\n' + banner + 'bar\n') == 'foo\nbar\n'
    assert filter_fn('foo\n' + banner + 'bar\n' + banner) == 'foo\nbar\n'

    # Partial matches are left alone, blank lines included.
    assert filter_fn('[banner] hello\n\n') == '[banner] hello\n\n'
    assert filter_fn('[banner] hello\ngoodbye\nfoo\n') == '[banner] hello\ngoodbye\nfoo\n'
    assert filter_fn('bar\n\nbaz\n') == 'bar\n\nbaz\n'

    # Single line prefixes still match line by line.
    filter_fn = basic_output_filter(
        filtered_prefixes=['[banner]', 'goodbye']
    )
    assert filter_fn(banner) == '\n'

    input_content = textwrap.dedent("""\
        [talker] I said: foo
        [talker] I said: bar
        [talker] I said: foobar
    """)
    output_content = input_content
    assert filter_fn(input_content) == output_content


def test_expect_output():
    output_text = textwrap.dedent("""\
        [talker] I said: foo
        [listener] I heard: bar
        [talker] I said: foo!
        [listener] I heard: baz""")
    output_lines = output_text.splitlines()

    assert expect_output(expected_text=output_text, text=output_text)
    assert expect_output(expected_text=output_text, text=output_text, strict=True)
    assert expect_output(expected_lines=output_lines, text=output_text)
    assert expect_output(expected_lines=output_lines, text=output_text, strict=True)
    assert expect_output(expected_text=output_text, lines=output_lines)
    assert expect_output(expected_text=output_text, lines=output_lines, strict=True)
    assert expect_output(expected_lines=output_lines, lines=output_lines)
    assert expect_output(expected_lines=output_lines, lines=output_lines, strict=True)

    assert expect_output(
        expected_text=re.compile(r'^\[talker\].*$', re.M), text=output_text
    )
    assert not expect_output(
        expected_text=re.compile(r'^\[listener\].*$', re.M),
        text=output_text, strict=True
    )
    assert expect_output(
        expected_lines=re.compile(r'^\[listener\].*$'), text=output_text
    )
    assert not expect_output(
        expected_lines=re.compile(r'^\[listener\].*$'),
        text=output_text, strict=True
    )
    assert expect_output(
        expected_lines=[
            re.compile(r'^\[talker\].*$', re.M),
            re.compile(r'^\[listener\].*$', re.M)
        ] * 2,
        text=output_text,
        strict=True
    )


def test_expected_output_from_file():
    # to test txt file
    output_text = 'test\btest'
    name = 'test_tools_expected_output_from_txt_file'
    # use the default encoding parameter
    expected_output = expected_output_from_file(
                        path=os.path.join(os.path.dirname(__file__), name)
                    )
    assert not expect_output(expected_lines=expected_output, text=output_text)
    # use the encoding parameter with 'unicode_escape'
    expected_output = expected_output_from_file(
                        path=os.path.join(os.path.dirname(__file__), name),
                        encoding='unicode_escape'
                    )
    assert expect_output(expected_lines=expected_output, text=output_text)

    # to test regex file
    output_text = 'test\btestaaaaa'
    name = 'test_tools_expected_output_from_regex_file'
    # use the default encoding parameter
    expected_output = expected_output_from_file(
                        path=os.path.join(os.path.dirname(__file__), name)
                    )
    assert not expect_output(expected_lines=expected_output, text=output_text)
    # use the encoding parameter with 'unicode_escape'
    expected_output = expected_output_from_file(
                        path=os.path.join(os.path.dirname(__file__), name),
                        encoding='unicode_escape'
                    )
    assert expect_output(expected_lines=expected_output, text=output_text)


def test_process_proxy():
    proc_output = launch_testing.io_handler.ActiveIoHandler()
    proc_info = launch_testing.proc_info_handler.ActiveProcInfoHandler()
    process_action = launch.actions.ExecuteProcess(cmd=['ls', '-las'], name='ls')
    proxy = ProcessProxy(process_action, proc_info, proc_output)

    # The process has not been started yet, so it has no output
    with pytest.raises(KeyError):
        proxy.output
    with pytest.raises(KeyError):
        proxy.stdout
    with pytest.raises(KeyError):
        proxy.stderr

    context = launch.launch_context.LaunchContext()
    process_action.prepare(context)

    assert not proxy.running
    assert not proxy.terminated

    proc_info.append(launch.events.process.ProcessStarted(
        action=process_action,
        name=process_action.name,
        cmd=process_action.cmd,
        cwd=process_action.cwd,
        env=process_action.env,
        pid=1001
    ))
    proc_output.track(process_action.name)

    assert proxy.running
    assert not proxy.terminated
    assert proxy.output == ''
    assert proxy.stdout == ''
    assert proxy.stderr == ''

    proc_output.append(launch.events.process.ProcessStdout(
        action=process_action,
        text='Foobar\n'.encode('utf-8'),
        name=process_action.name,
        cmd=process_action.cmd,
        cwd=process_action.cwd,
        env=process_action.env,
        pid=1001
    ))

    assert proxy.running
    assert not proxy.terminated
    assert proxy.output == 'Foobar\n'
    assert proxy.stdout == 'Foobar\n'
    assert proxy.stderr == ''

    proc_output.append(launch.events.process.ProcessStderr(
        action=process_action,
        text='Warning!\n'.encode('utf-8'),
        name=process_action.name,
        cmd=process_action.cmd,
        cwd=process_action.cwd,
        env=process_action.env,
        pid=1001
    ))

    assert proxy.running
    assert not proxy.terminated
    assert proxy.output == 'Foobar\nWarning!\n'
    assert proxy.stdout == 'Foobar\n'
    assert proxy.stderr == 'Warning!\n'

    proc_info.append(launch.events.process.ProcessExited(
        action=process_action,
        returncode=0,
        name=process_action.name,
        cmd=process_action.cmd,
        cwd=process_action.cwd,
        env=process_action.env,
        pid=1001
    ))

    assert not proxy.running
    assert proxy.terminated
    assert proxy.exit_code == 0
    assert proxy.output == 'Foobar\nWarning!\n'
    assert proxy.stdout == 'Foobar\n'
    assert proxy.stderr == 'Warning!\n'
