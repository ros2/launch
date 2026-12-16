Reference
=========

This page summarizes what a launch test can use.
The `Python API <modules.html>`__ pages have the full signatures.

.. contents:: On this page
   :local:
   :depth: 1

The ``launch_test`` command
---------------------------

.. code-block:: text

   launch_test [-h] [--package-name PACKAGE_NAME] [--test-name TEST_NAME] [-v] [-s]
               [--junit-xml XMLPATH] launch_test_file [launch_arguments ...]

.. list-table::
   :header-rows: 1

   * - Option
     - Meaning
   * - ``launch_test_file``
     - Path to the launch test.
   * - ``launch_arguments``
     - Launch arguments, as ``name:=value``.
   * - ``-s``, ``--show-args``
     - List the arguments of the test and exit.
   * - ``-v``, ``--verbose``
     - Print debug output from ``launch``.
   * - ``--junit-xml XMLPATH``
     - Write a JUnit XML report.
   * - ``--package-name NAME``
     - Package name for the report.
   * - ``--test-name NAME``
     - Test name for the report.

The exit code is 0 when all the tests pass, and 1 otherwise.

With ``pytest``, the ``launch_testing`` plugin runs every collected file that has a ``generate_test_description()`` function.
Use ``--launch-args name:=value`` to pass launch arguments.
Files ending in ``.launch.py`` are not collected.

The launch test file
--------------------

``generate_test_description()``
   Returns a :class:`launch.LaunchDescription`, or a tuple of a launch description and a dictionary.
   The dictionary entries are passed to the tests by name.
   The launch description must contain a :class:`~launch_testing.actions.ReadyToTest` action.
   Mark it with ``@pytest.mark.launch_test`` to run the file with ``pytest``.

Active tests
   ``unittest.TestCase`` classes without a decorator.
   They run while the processes run, after ``ReadyToTest``.

Post-shutdown tests
   ``unittest.TestCase`` classes decorated with ``@launch_testing.post_shutdown_test()``.
   They run after all the processes have stopped.

Decorators
----------

For ``generate_test_description()``:

* :func:`@launch_testing.parametrize(argnames, argvalues) <launch_testing.parametrize>`: run the launch test once for each value.
  Place it above the other ``launch_testing`` decorators.
* :func:`@launch_testing.markers.keep_alive <launch_testing.markers.keep_alive>`: keep ``launch`` running until the active tests finish, even if all the processes have exited.
* :func:`@launch_testing.ready_to_test_action_timeout(timeout) <launch_testing.ready_to_test_action_timeout>`: wait ``timeout`` seconds for ``ReadyToTest``, instead of 15.

For test classes and methods:

* :func:`@launch_testing.post_shutdown_test() <launch_testing.post_shutdown_test>`: run the class after shutdown.
* :func:`@launch_testing.markers.retry_on_failure(times, delay=None) <launch_testing.markers.retry_on_failure>`: run the method again while it raises ``AssertionError``.

Actions and event handlers
--------------------------

.. list-table::
   :header-rows: 1

   * - Name
     - Use
   * - :class:`launch_testing.actions.ReadyToTest`
     - Start the active tests when it runs.
   * - :class:`launch_testing.event_handlers.StdoutReadyListener`
     - Run actions when a process prints a text.
   * - :class:`launch_testing.actions.GTest`
     - Run a GTest executable, with a ``timeout``.
   * - :class:`launch_testing.actions.PyTest`
     - Run ``pytest`` on a file, with a ``timeout``.
   * - :func:`launch_testing.util.KeepAliveProc`
     - A process that runs until ``launch`` shuts down.

``GTest`` and ``PyTest`` are ``ExecuteProcess`` actions that run a test as one of the processes, and send it SIGINT after ``timeout`` seconds.
If the test is still running ``kill_timeout`` seconds later (5 by default), it gets SIGTERM.

Test arguments
--------------

A test method, ``setUp``, ``tearDown``, ``setUpClass`` or ``tearDownClass`` receives these objects when it has an argument with the same name:

.. list-table::
   :header-rows: 1

   * - Argument
     - Active tests
     - Post-shutdown tests
   * - ``proc_output``
     - :class:`~launch_testing.ActiveIoHandler`
     - :class:`~launch_testing.IoHandler`
   * - ``proc_info``
     - :class:`~launch_testing.ActiveProcInfoHandler`
     - :class:`~launch_testing.ProcInfoHandler`
   * - ``test_args``
     - ``dict``
     - ``dict``
   * - ``launch_service``
     - :class:`launch.LaunchService`
     - (not available)
   * - context entries
     - any object
     - any object
   * - parametrize arguments
     - any object
     - any object

The same objects are also set as attributes (``self.proc_output``, ...), but that is deprecated and prints a warning.

``proc_output``
   * ``proc_output[process]``: list of the :class:`launch.events.process.ProcessIO` events of a process.
   * ``processes()``: the actions of the processes that printed something.
   * ``process_names()``: the names of the processes that started.
   * ``assertWaitFor(expected_output, process=None, cmd_args=None, *, strict_proc_matching=True, output_filter=None, timeout=10, strip_ansi_escape_sequences=True, stream='stderr')``: wait for some output; active tests only.
   * ``waitFor(...)``: same arguments, returns ``True`` or ``False`` instead of failing.

``proc_info``
   * ``proc_info[process]``: the last event of a process, :class:`launch.events.process.ProcessStarted` or :class:`launch.events.process.ProcessExited`, which has ``returncode``.
   * ``processes()``, ``process_names()``: the actions and names of the processes that started.
   * ``assertWaitForShutdown(process, cmd_args=None, *, timeout=10)``: wait until a process exits; active tests only.
   * ``assertWaitForStartup(process, cmd_args=None, *, timeout=10)``: wait until a process starts; active tests only.

Assertions
----------

All in :mod:`launch_testing.asserts`:

* :func:`~launch_testing.asserts.assertInStdout`, :func:`~launch_testing.asserts.assertInStderr`, :func:`~launch_testing.asserts.assertInStream`: check that a process printed some text.
* :func:`~launch_testing.asserts.assertExitCodes`: check the exit codes of the processes; by default, that they are ``EXIT_OK``.
* :func:`~launch_testing.asserts.assertSequentialStdout`: a context manager whose ``assertInStdout(text)`` checks that the texts appear in order.
* ``EXIT_OK`` (0), ``EXIT_SIGINT`` (130), ``EXIT_SIGQUIT`` (131), ``EXIT_SIGKILL`` (137), ``EXIT_SIGSEGV`` (139): exit codes for ``assertExitCodes``.
* ``NO_CMD_ARGS``: as ``cmd_args``, matches a process started without arguments.

Choosing processes
------------------

The ``process`` argument of the assertions and of the ``proc_output`` and ``proc_info`` methods can be:

* An ``ExecuteProcess`` action (or a ``Node``, which is an ``ExecuteProcess``): only that process.
* A string: the processes whose name contains it, like ``'counter'`` for ``counter-1``.
  ``cmd_args`` (a string or a list) also requires these arguments in the command line.
  More than one match is an error, unless ``strict_proc_matching=False``.
* ``None``: all the processes.

:func:`launch_testing.util.resolveProcesses` does this lookup, and raises :class:`~launch_testing.util.NoMatchingProcessException` when nothing matches.
A process is only found by ``proc_output`` after it has printed something.

Tools
-----

:mod:`launch_testing.tools` helps tests that start processes themselves or compare long outputs:

* :func:`~launch_testing.tools.launch_process`: start an ``ExecuteProcess`` from an active test; returns a :class:`~launch_testing.tools.ProcessProxy`.
* :class:`~launch_testing.tools.ProcessProxy`: ``wait_for_output()``, ``wait_for_shutdown()``, ``output``, ``stdout``, ``stderr``, ``running``, ``terminated``, ``exit_code``.
* :func:`~launch_testing.tools.basic_output_filter`: build a filter that drops lines by prefix or regular expression.
* :func:`~launch_testing.tools.expect_output`: compare text or lines with the expected ones.
* :func:`~launch_testing.tools.expected_output_from_file`: read the expected output from a ``.txt`` or ``.regex`` file.

:mod:`launch_testing.legacy` has the ``LaunchTestService`` API used before ``launch_test`` existed.
