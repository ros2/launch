Tutorials
=========

Each tutorial is a complete launch test that was run with ``launch_test``.
The outputs shown are from those runs; only process IDs, times and the log directory are replaced.
The scripts started by the tests (``counter.py`` and the others) are in the same directory as the test, and :doc:`getting_started` shows ``counter.py``.

.. contents:: On this page
   :local:
   :depth: 1

Checking output and exit codes
------------------------------

This test starts two processes.
``counter.py`` runs until it is stopped, and ``finisher.py`` prints a warning to ``stderr`` and exits with code 3:

.. code-block:: python

   import sys
   import time

   print('Working')
   time.sleep(1.0)
   print('warning: battery low', file=sys.stderr)
   print('Task done')
   sys.exit(3)

``test_two_processes.py``:

.. code-block:: python

   import os
   import re
   import sys
   import unittest

   import launch
   import launch.actions
   import launch_testing
   import launch_testing.actions
   import launch_testing.asserts
   import pytest

   HERE = os.path.dirname(__file__)


   @pytest.mark.launch_test
   def generate_test_description():
       counter = launch.actions.ExecuteProcess(
           cmd=[sys.executable, '-u', os.path.join(HERE, 'counter.py')],
           name='counter',
       )
       finisher = launch.actions.ExecuteProcess(
           cmd=[sys.executable, '-u', os.path.join(HERE, 'finisher.py')],
           name='finisher',
       )
       return launch.LaunchDescription([
           counter,
           finisher,
           launch_testing.actions.ReadyToTest(),
       ]), {'counter': counter, 'finisher': finisher}


   class TestWhileRunning(unittest.TestCase):

       def test_counter_by_regex(self, proc_output, counter):
           proc_output.assertWaitFor(
               re.compile(r'Count [2-4]'), process=counter, stream='stdout', timeout=5)

       def test_finisher_warns(self, proc_output):
           # Look up the process by name, and read stderr (the default stream).
           proc_output.assertWaitFor('battery low', process='finisher', timeout=5)

       def test_finisher_exits(self, proc_info, finisher):
           proc_info.assertWaitForShutdown(process=finisher, timeout=5)


   @launch_testing.post_shutdown_test()
   class TestAfterShutdown(unittest.TestCase):

       def test_exit_codes(self, proc_info, counter, finisher):
           launch_testing.asserts.assertExitCodes(proc_info, process=counter)
           launch_testing.asserts.assertExitCodes(proc_info, [3], process=finisher)

       def test_finisher_output(self, proc_output, finisher):
           launch_testing.asserts.assertInStdout(proc_output, 'Task done', finisher)
           launch_testing.asserts.assertInStderr(proc_output, 'warning: battery low', finisher)

The tests use several ways to choose a process and the text to look for:

* ``process`` can be the action itself (``counter``), or a string that is part of the process name (``'finisher'`` matches ``finisher-2``).
  Without ``process``, the check looks at every process.
  If a string matches more than one process, the check raises an error, unless ``strict_proc_matching=False`` is passed.
* The expected text can be a string or a compiled regular expression.
* ``assertWaitFor`` reads ``stderr`` unless ``stream='stdout'`` is given.
  ``assertInStdout`` and ``assertInStderr`` choose the stream by their name.
* ``proc_info.assertWaitForShutdown()`` waits until a process exits.
  ``proc_info.assertWaitForStartup()`` waits until it starts.
* :func:`~launch_testing.asserts.assertExitCodes` checks every process by default, and accepts a list of allowed exit codes.
  The constants ``EXIT_OK``, ``EXIT_SIGINT``, ``EXIT_SIGQUIT``, ``EXIT_SIGKILL`` and ``EXIT_SIGSEGV`` are in :mod:`launch_testing.asserts`.

.. code-block:: console

   $ launch_test test_two_processes.py

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_counter_by_regex (test_two_processes.TestWhileRunning.test_counter_by_regex) ... [INFO] [counter-1]: process started with pid [N]
   [INFO] [finisher-2]: process started with pid [N]
   ok
   test_finisher_exits (test_two_processes.TestWhileRunning.test_finisher_exits) ... [finisher-2] warning: battery low
   [ERROR] [finisher-2]: process has died [pid N, exit code 3, cmd '/usr/bin/python3 -u ./finisher.py'].
   ok
   test_finisher_warns (test_two_processes.TestWhileRunning.test_finisher_warns) ... ok

   ----------------------------------------------------------------------
   Ran 3 tests in X.XXXs

   OK
   [INFO] [counter-1]: sending signal 'SIGINT' to process[counter-1]
   [INFO] [counter-1]: process has finished cleanly [pid N]
   test_exit_codes (test_two_processes.TestAfterShutdown.test_exit_codes) ... ok
   test_finisher_output (test_two_processes.TestAfterShutdown.test_finisher_output) ... ok

   ----------------------------------------------------------------------
   Ran 2 tests in X.XXXs

   OK

``launch`` reports ``process has died`` for ``finisher`` because it exits with a code other than 0.
The test expects that code, so it still passes.
The active tests run in alphabetical order, as in any ``unittest`` test case.

.. _exit-by-themselves:

Testing processes that exit by themselves
-----------------------------------------

``launch_test`` expects to stop the processes itself when the active tests finish.
If every process exits on its own, ``launch`` has nothing left to do and shuts down, even if an active test is still running.
This test checks the output of ``finisher.py`` after it has exited:

.. code-block:: python

   import os
   import sys
   import time
   import unittest

   import launch
   import launch.actions
   import launch_testing
   import launch_testing.actions
   import launch_testing.asserts
   import launch_testing.markers
   import pytest

   HERE = os.path.dirname(__file__)


   @pytest.mark.launch_test
   @launch_testing.markers.keep_alive
   def generate_test_description():
       return launch.LaunchDescription([
           launch.actions.ExecuteProcess(
               cmd=[sys.executable, '-u', os.path.join(HERE, 'finisher.py')],
               name='finisher',
           ),
           launch_testing.actions.ReadyToTest(),
       ])


   class TestFinisher(unittest.TestCase):

       def test_reports_done(self, proc_output, proc_info):
           proc_info.assertWaitForShutdown(process='finisher', timeout=5)
           time.sleep(1.0)  # Some slow check after the process has exited
           proc_output.assertWaitFor('Task done', process='finisher', stream='stdout')


   @launch_testing.post_shutdown_test()
   class TestFinisherExit(unittest.TestCase):

       def test_exit_code(self, proc_info):
           launch_testing.asserts.assertExitCodes(proc_info, [3])

Without the :func:`@launch_testing.markers.keep_alive <launch_testing.markers.keep_alive>` decorator, the test fails while the active test is still running:

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_reports_done (test_short_lived_no_keep_alive.TestFinisher.test_reports_done) ... [INFO] [finisher-1]: process started with pid [N]
   [finisher-1] warning: battery low
   [ERROR] [finisher-1]: process has died [pid N, exit code 3, cmd '/usr/bin/python3 -u ./finisher.py'].
   Processes under test stopped before tests completed
   Process 'finisher-1' exited with 3
   ##### 'finisher-1' output #####
   Working

   warning: battery low

   Task done

   ###############################

With ``keep_alive``, ``launch`` keeps running until the active tests finish:

.. code-block:: console

   $ launch_test test_short_lived.py

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_reports_done (test_short_lived.TestFinisher.test_reports_done) ... [INFO] [finisher-1]: process started with pid [N]
   [finisher-1] warning: battery low
   [ERROR] [finisher-1]: process has died [pid N, exit code 3, cmd '/usr/bin/python3 -u ./finisher.py'].
   ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK
   test_exit_code (test_short_lived.TestFinisherExit.test_exit_code) ... ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK

Another option is to add :func:`launch_testing.util.KeepAliveProc` to the launch description.
It starts a process that runs until ``launch`` shuts down.
Its exit code also counts in ``assertExitCodes``, so pass ``process=`` to check only the processes under test.

The same thing happens if there are no active tests at all: ``launch`` shuts down right after ``ReadyToTest``, and may stop the processes before they print anything.
To test a process that is expected to finish, add an active test that waits for it with ``proc_info.assertWaitForShutdown()``.

Passing launch arguments to a test
----------------------------------

A launch test can declare launch arguments, like any launch file.
The values given on the command line are also available to the tests, in the ``test_args`` dictionary.
``test_with_args.py`` starts a process that prints the ``greeting`` argument:

.. code-block:: python

   import os
   import sys
   import unittest

   import launch
   import launch.actions
   import launch.substitutions
   import launch_testing
   import launch_testing.actions
   import launch_testing.markers
   import pytest

   HERE = os.path.dirname(__file__)


   @pytest.mark.launch_test
   @launch_testing.markers.keep_alive
   def generate_test_description():
       return launch.LaunchDescription([
           launch.actions.DeclareLaunchArgument(
               'greeting', description='Text that the process prints.'),
           launch.actions.ExecuteProcess(
               cmd=[sys.executable, '-u', '-c', 'import sys; print(sys.argv[1])',
                    launch.substitutions.LaunchConfiguration('greeting')],
               name='greeter',
           ),
           launch_testing.actions.ReadyToTest(),
       ])


   class TestGreeterRuns(unittest.TestCase):

       def test_greeter_finishes(self, proc_info):
           proc_info.assertWaitForShutdown(process='greeter', timeout=5)


   @launch_testing.post_shutdown_test()
   class TestGreeting(unittest.TestCase):

       def test_prints_greeting(self, proc_output, test_args):
           launch_testing.asserts.assertInStdout(proc_output, test_args['greeting'], 'greeter')

``--show-args`` lists the arguments that the test accepts:

.. code-block:: console

   $ launch_test test_with_args.py --show-args

.. code-block:: text

   Arguments (pass arguments as '<name>:=<value>'):

       'greeting':
           Text that the process prints.

Pass the arguments as ``name:=value``:

.. code-block:: console

   $ launch_test test_with_args.py greeting:=hola

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_greeter_finishes (test_with_args.TestGreeterRuns.test_greeter_finishes) ... [INFO] [greeter-1]: process started with pid [N]
   [INFO] [greeter-1]: process has finished cleanly [pid N]
   ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK
   test_prints_greeting (test_with_args.TestGreeting.test_prints_greeting) ... ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK

Without the argument, ``launch`` refuses to start, and the test fails:

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Included launch description missing required argument 'greeting' (description: 'Text that the process prints.'), given: []
   Processes under test stopped before tests completed

With ``pytest``, pass the arguments with ``--launch-args``:

.. code-block:: console

   $ python3 -m pytest test_with_args.py --launch-args greeting:=hola

Running a test with different parameters
----------------------------------------

:func:`launch_testing.parametrize` runs the whole launch test once for each value, like ``@pytest.mark.parametrize``.
The value is passed to ``generate_test_description()``, and to every test that has an argument with the same name.
``ticker.py`` prints a line every ``period`` seconds:

.. code-block:: python

   import sys
   import time

   period = float(sys.argv[1])
   try:
       while True:
           print(f'tick every {period} s')
           time.sleep(period)
   except KeyboardInterrupt:
       pass

``test_parametrized.py``:

.. code-block:: python

   import os
   import sys
   import unittest

   import launch
   import launch.actions
   import launch_testing
   import launch_testing.actions
   import pytest

   HERE = os.path.dirname(__file__)


   @pytest.mark.launch_test
   @launch_testing.parametrize('period', ['0.5', '0.1'])
   def generate_test_description(period):
       return launch.LaunchDescription([
           launch.actions.ExecuteProcess(
               cmd=[sys.executable, '-u', os.path.join(HERE, 'ticker.py'), period],
               name='ticker',
           ),
           launch_testing.actions.ReadyToTest(),
       ])


   class TestTicker(unittest.TestCase):

       def test_ticks(self, proc_output, period):
           proc_output.assertWaitFor(f'tick every {period} s', process='ticker', stream='stdout')

.. code-block:: console

   $ launch_test test_parametrized.py

.. code-block:: text


   Starting test run test_parametrized.test_parametrized.launch_tests[0.5]
   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_ticks[0.5] (test_parametrized.TestTicker.test_ticks[0.5]) ... [INFO] [ticker-1]: process started with pid [N]
   ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK
   [INFO] [ticker-1]: sending signal 'SIGINT' to process[ticker-1]
   [INFO] [ticker-1]: process has finished cleanly [pid N]

   ----------------------------------------------------------------------
   Ran 0 tests in X.XXXs

   NO TESTS RAN

   Starting test run test_parametrized.test_parametrized.launch_tests[0.1]
   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_ticks[0.1] (test_parametrized.TestTicker.test_ticks[0.1]) ... [INFO] [ticker-2]: process started with pid [N]
   ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK
   [INFO] [ticker-2]: sending signal 'SIGINT' to process[ticker-2]
   [INFO] [ticker-2]: process has finished cleanly [pid N]

   ----------------------------------------------------------------------
   Ran 0 tests in X.XXXs

   NO TESTS RAN

The test names get the value in brackets, like ``test_ticks[0.5]``.
To pass several arguments, separate their names with commas and give a tuple for each run: ``@launch_testing.parametrize('a, b', [(1, 2), (3, 4)])``.

.. note::

   Put ``@launch_testing.parametrize`` above ``@launch_testing.markers.keep_alive`` and ``@launch_testing.ready_to_test_action_timeout``.
   These two decorators do not have any effect when they are placed above ``parametrize``.

Starting the tests when the processes are ready
-----------------------------------------------

A ``ReadyToTest`` action at the top level of the launch description runs right after the processes are started, not when they are ready.
Many processes need some time before they can be tested.
``slow_server.py`` takes some seconds (2 by default) before it prints ``Server ready``:

.. code-block:: python

   import sys
   import time

   startup_time = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
   print('Loading map...')
   time.sleep(startup_time)
   print('Server ready')
   try:
       while True:
           time.sleep(0.1)
   except KeyboardInterrupt:
       pass

:class:`~launch_testing.event_handlers.StdoutReadyListener` runs actions when a process prints a given text.
Put the ``ReadyToTest`` action there to start the tests only after ``Server ready``:

.. code-block:: python

   import os
   import sys
   import unittest

   import launch
   import launch.actions
   import launch_testing
   import launch_testing.actions
   import launch_testing.event_handlers
   import pytest

   HERE = os.path.dirname(__file__)


   @pytest.mark.launch_test
   def generate_test_description():
       server = launch.actions.ExecuteProcess(
           cmd=[sys.executable, '-u', os.path.join(HERE, 'slow_server.py')],
           name='server',
       )
       return launch.LaunchDescription([
           server,
           launch.actions.RegisterEventHandler(
               launch_testing.event_handlers.StdoutReadyListener(
                   target_action=server,
                   ready_txt='Server ready',
                   actions=[launch_testing.actions.ReadyToTest()],
               )
           ),
       ])


   class TestServer(unittest.TestCase):

       def test_server_is_ready(self, proc_output):
           # The tests start after 'Server ready', so there is no need to wait long.
           proc_output.assertWaitFor('Server ready', process='server', stream='stdout', timeout=0.5)

.. code-block:: console

   $ launch_test test_ready_on_output.py

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   [INFO] [server-1]: process started with pid [N]
   test_server_is_ready (test_ready_on_output.TestServer.test_server_is_ready) ... ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK
   [INFO] [server-1]: sending signal 'SIGINT' to process[server-1]
   [INFO] [server-1]: process has finished cleanly [pid N]

   ----------------------------------------------------------------------
   Ran 0 tests in X.XXXs

   NO TESTS RAN

``launch_testing`` looks for the ``ReadyToTest`` action when it loads the test, so the action must be part of the launch description.
It can be inside an event handler that lists its actions, like ``StdoutReadyListener``, ``OnProcessStart(on_start=[...])`` or a ``TimerAction``.
It cannot be created inside a Python function that runs later; ``launch_test`` then fails with ``generate_test_description functions must return a LaunchDescription containing a ReadyToTest action``.

By default, the tests fail if ``ReadyToTest`` does not run within 15 seconds.
:func:`@launch_testing.ready_to_test_action_timeout <launch_testing.ready_to_test_action_timeout>` changes this time.
For example, if ``slow_server.py`` gets ``5`` as its argument, so that it takes 5 seconds, and the test has ``@launch_testing.ready_to_test_action_timeout(3)``, the test fails:

.. code-block:: text

   Timed out waiting for processes to start up

With ``@launch_testing.ready_to_test_action_timeout(10)``, it passes.

Starting a process from a test
------------------------------

An active test can also start a process itself, for example to run a command line tool against the processes under test.
:func:`launch_testing.tools.launch_process` starts an ``ExecuteProcess`` action through ``launch_service``, and returns a :class:`~launch_testing.tools.ProcessProxy` to wait for it and read its output.
When the ``with`` block ends, the process is stopped if it is still running.

.. code-block:: python

   import os
   import sys
   import unittest

   import launch
   import launch.actions
   import launch_testing
   import launch_testing.actions
   import launch_testing.markers
   import launch_testing.tools
   import pytest

   HERE = os.path.dirname(__file__)


   @pytest.mark.launch_test
   @launch_testing.markers.keep_alive
   def generate_test_description():
       return launch.LaunchDescription([
           launch_testing.actions.ReadyToTest(),
       ])


   class TestFinisher(unittest.TestCase):

       def test_finisher(self, launch_service, proc_info, proc_output):
           finisher = launch.actions.ExecuteProcess(
               cmd=[sys.executable, '-u', os.path.join(HERE, 'finisher.py')],
               name='finisher',
           )
           with launch_testing.tools.launch_process(
               launch_service, finisher, proc_info, proc_output
           ) as process:
               self.assertTrue(process.wait_for_shutdown(timeout=5))
           self.assertEqual(process.exit_code, 3)
           self.assertIn('Task done', process.stdout)
           self.assertIn('battery low', process.stderr)

.. code-block:: console

   $ launch_test test_launch_process.py

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_finisher (test_launch_process.TestFinisher.test_finisher) ... [INFO] [finisher-1]: process started with pid [N]
   [finisher-1] warning: battery low
   [ERROR] [finisher-1]: process has died [pid N, exit code 3, cmd '/usr/bin/python3 -u ./finisher.py'].
   ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK

   ----------------------------------------------------------------------
   Ran 0 tests in X.XXXs

   NO TESTS RAN

The launch description has no processes, so it needs ``keep_alive``: otherwise ``launch`` would shut down as soon as ``ReadyToTest`` runs.

Retrying a check
----------------

:func:`@launch_testing.markers.retry_on_failure <launch_testing.markers.retry_on_failure>` runs a test method again while it fails with an ``AssertionError``, up to ``times`` times, waiting ``delay`` seconds between tries:

.. code-block:: python

   import os
   import sys
   import unittest

   import launch
   import launch.actions
   import launch_testing
   import launch_testing.actions
   import launch_testing.asserts
   import launch_testing.markers
   import pytest

   HERE = os.path.dirname(__file__)


   @pytest.mark.launch_test
   def generate_test_description():
       return launch.LaunchDescription([
           launch.actions.ExecuteProcess(
               cmd=[sys.executable, '-u', os.path.join(HERE, 'counter.py')],
               name='counter',
           ),
           launch_testing.actions.ReadyToTest(),
       ])


   class TestCounter(unittest.TestCase):

       @launch_testing.markers.retry_on_failure(times=10, delay=0.5)
       def test_reaches_three(self, proc_output):
           # Wait until the counter prints something, so that it can be looked up.
           proc_output.assertWaitFor('Count 1', process='counter', stream='stdout')
           # Retried every 0.5 s, up to 10 times, while it raises AssertionError.
           launch_testing.asserts.assertInStdout(proc_output, 'Count 3', 'counter')

The method is only retried on ``AssertionError``.
Looking up a process that has not printed anything yet raises ``NoMatchingProcessException`` instead, so the test first waits for the first line.
Most checks can use ``assertWaitFor`` with a ``timeout`` instead of retries.

Writing test reports
--------------------

``--junit-xml`` writes the results in JUnit XML format, which CI systems can read:

.. code-block:: console

   $ launch_test test_counter.py --junit-xml results.xml

.. code-block:: xml

   <?xml version="1.0" ?>
   <testsuites name="test_counter.test_counter" tests="3" failures="0" errors="0" time="X">
     <testsuite name="test_counter.test_counter.launch_tests" tests="3" failures="0" errors="0" skipped="0" time="X">
       <testcase classname="test_counter.TestCounterIsRunning" name="test_counts_to_three" time="X"/>
       <testcase classname="test_counter.TestCounterShutdown" name="test_exit_code" time="X"/>
       <testcase classname="test_counter.TestCounterShutdown" name="test_output_order" time="X"/>
     </testsuite>
   </testsuites>

``--package-name`` and ``--test-name`` change the names in the report, so that the results of several packages can be put together.

Running launch tests with colcon
--------------------------------

In an ``ament_cmake`` package, ``add_launch_test()`` from ``launch_testing_ament_cmake`` registers a launch test with CTest, so that ``colcon test`` runs it.
Add the dependency to ``package.xml``:

.. code-block:: xml

   <test_depend>launch_testing_ament_cmake</test_depend>

And call ``add_launch_test()`` in ``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(my_package)

   find_package(ament_cmake REQUIRED)

   if(BUILD_TESTING)
     find_package(launch_testing_ament_cmake REQUIRED)
     add_launch_test(test/test_counter.py)
   endif()

   ament_package()

With ``test_counter.py`` and ``counter.py`` in the ``test`` directory of the package:

.. code-block:: console

   $ colcon build --packages-select my_package
   $ colcon test --packages-select my_package
   $ colcon test-result --all

.. code-block:: text

   build/my_package/Testing/<date>/Test.xml: 1 test, 0 errors, 0 failures, 0 skipped
   build/my_package/test_results/my_package/test_test_counter.py.xunit.xml: 3 tests, 0 errors, 0 failures, 0 skipped

   Summary: 4 tests, 0 errors, 0 failures, 0 skipped

The documentation of ``launch_testing_ament_cmake`` explains the options of ``add_launch_test()``, like ``TIMEOUT`` and ``ARGS``.
In ``ament_python`` packages, ``colcon test`` runs ``pytest``, which runs the launch tests through the ``pytest`` plugin.
