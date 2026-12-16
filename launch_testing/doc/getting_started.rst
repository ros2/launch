Getting started
===============

``launch_testing`` runs integration tests against processes started by `launch <https://docs.ros.org/en/rolling/p/launch/>`__.
A launch test is a Python file that describes which processes to start, and which ``unittest`` tests to run while they run and after they stop.
The tests can check what the processes print and how they exit.

This page writes a first launch test, runs it, and explains the order in which things happen.
:doc:`tutorials` covers the rest of the features, and :doc:`reference` lists the API.

Writing a first launch test
---------------------------

The process under test is a small Python script that counts until it is stopped with Ctrl+C.
Save it as ``counter.py``:

.. code-block:: python

   import sys
   import time

   print('Starting up')
   try:
       for i in range(1, 1000):
           print(f'Count {i}')
           time.sleep(0.5)
   except KeyboardInterrupt:
       print('Shutting down')
       sys.exit(0)

The launch test lives next to it, in ``test_counter.py``:

.. code-block:: python

   import os
   import sys
   import unittest

   import launch
   import launch.actions
   import launch_testing
   import launch_testing.actions
   import launch_testing.asserts
   import pytest


   @pytest.mark.launch_test
   def generate_test_description():
       counter = launch.actions.ExecuteProcess(
           cmd=[sys.executable, '-u', os.path.join(os.path.dirname(__file__), 'counter.py')],
           name='counter',
           output='screen',
       )
       return launch.LaunchDescription([
           counter,
           launch_testing.actions.ReadyToTest(),
       ]), {'counter': counter}


   class TestCounterIsRunning(unittest.TestCase):

       def test_counts_to_three(self, proc_output, counter):
           proc_output.assertWaitFor('Count 3', process=counter, timeout=5, stream='stdout')


   @launch_testing.post_shutdown_test()
   class TestCounterShutdown(unittest.TestCase):

       def test_exit_code(self, proc_info):
           launch_testing.asserts.assertExitCodes(proc_info)

       def test_output_order(self, proc_output, counter):
           with launch_testing.asserts.assertSequentialStdout(proc_output, counter) as cm:
               cm.assertInStdout('Starting up')
               cm.assertInStdout('Count 1')
               cm.assertInStdout('Count 3')
               cm.assertInStdout('Shutting down')

A launch test has three parts:

``generate_test_description()``
   Returns the :class:`launch.LaunchDescription` with the processes to start.
   It must include a :class:`~launch_testing.actions.ReadyToTest` action, which tells ``launch_testing`` when to start the tests.
   It can also return a dictionary, as the second item of a tuple.
   Its entries are passed to the tests, so here the tests receive the ``counter`` action.
   The ``@pytest.mark.launch_test`` marker is only needed to run the file with ``pytest``.

Active tests
   Each ``unittest.TestCase`` class runs while the processes are running.
   ``TestCounterIsRunning`` waits up to 5 seconds until ``counter`` prints ``Count 3``.

Post-shutdown tests
   Classes decorated with :func:`@launch_testing.post_shutdown_test() <launch_testing.post_shutdown_test>` run after all the processes have stopped.
   ``TestCounterShutdown`` checks that ``counter`` exited with code 0, and that its output came in the expected order.

The test methods ask for the objects they need by naming them as arguments.
``proc_output`` holds the output of every process, ``proc_info`` their start and exit events, and ``counter`` comes from the dictionary returned by ``generate_test_description()``.

.. note::

   ``proc_output.assertWaitFor()`` looks at ``stderr`` by default.
   Pass ``stream='stdout'`` to check what a process prints with ``print()``.
   When it times out, the error says which text, stream and process it was waiting for.

Running the test
----------------

Run the file with ``launch_test``:

.. code-block:: console

   $ launch_test test_counter.py

.. code-block:: text

   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_counts_to_three (test_counter.TestCounterIsRunning.test_counts_to_three) ... [INFO] [counter-1]: process started with pid [N]
   [counter-1] Starting up
   [counter-1] Count 1
   [counter-1] Count 2
   [counter-1] Count 3
   ok

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   OK
   [INFO] [counter-1]: sending signal 'SIGINT' to process[counter-1]
   [counter-1] Shutting down
   [INFO] [counter-1]: process has finished cleanly [pid N]
   test_exit_code (test_counter.TestCounterShutdown.test_exit_code) ... ok
   test_output_order (test_counter.TestCounterShutdown.test_output_order) ... ok

   ----------------------------------------------------------------------
   Ran 2 tests in X.XXXs

   OK

The active test passes as soon as ``Count 3`` appears.
Then ``launch_test`` stops ``counter`` with SIGINT and runs the two post-shutdown tests.
The exit code of ``launch_test`` is 0 when all the tests pass, and 1 otherwise.

Launch tests can also run with ``pytest``, because ``launch_testing`` installs a ``pytest`` plugin.
Each launch test file counts as one ``pytest`` test:

.. code-block:: console

   $ python3 -m pytest test_counter.py

.. code-block:: text

   test_counter.py .                                                        [100%]

   ============================== 1 passed in X.XXXs ===============================

When a test fails
-----------------

If ``Count 3`` is replaced with ``Count 30`` in both test classes, both checks fail.
``assertWaitFor`` gives up after its 5 second timeout, and ``assertSequentialStdout`` shows the output around the last line it matched:

.. code-block:: text

   ======================================================================
   FAIL: test_counts_to_three (test_counter.TestCounterIsRunning.test_counts_to_three)
   ----------------------------------------------------------------------
   Traceback (most recent call last):
     File "./test_counter.py", line 29, in test_counts_to_three
       proc_output.assertWaitFor('Count 30', process=counter, timeout=5, stream='stdout')
       ~~~~~~~~~~~~~~~~~~~~~~~~~^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
     File "<launch_testing>/launch_testing/io_handler.py", line 173, in assertWaitFor
       assert success, 'Timed out after {} s waiting for {!r} in the {} of {}'.format(
              ^^^^^^^
   AssertionError: Timed out after 5 s waiting for 'Count 30' in the stdout of process 'counter-1'

   ----------------------------------------------------------------------
   Ran 1 test in X.XXXs

   FAILED (failures=1)
   [INFO] [counter-1]: sending signal 'SIGINT' to process[counter-1]
   [counter-1] Shutting down
   [INFO] [counter-1]: process has finished cleanly [pid N]
   test_exit_code (test_counter.TestCounterShutdown.test_exit_code) ... ok
   test_output_order (test_counter.TestCounterShutdown.test_output_order) ... FAIL

   ======================================================================
   FAIL: test_output_order (test_counter.TestCounterShutdown.test_output_order)
   ----------------------------------------------------------------------
   Traceback (most recent call last):
     File "./test_counter.py", line 42, in test_output_order
       cm.assertInStdout('Count 30')
       ~~~~~~~~~~~~~~~~~^^^^^^^^^^^^
     File "<launch_testing>/launch_testing/asserts/assert_sequential_output.py", line 62, in assertInStdout
       assert False, (
              ^^^^^
   AssertionError: 'Count 30' not found in sequence after previous match.  The output near the last matched line:
   Starting up
   Count 1
   Count 2
   Count 3
   Count 4

   ----------------------------------------------------------------------
   Ran 2 tests in X.XXXs

   FAILED (failures=1)

``launch_test`` then exits with code 1.

How a launch test runs
----------------------

.. image:: images/lifecycle.png
   :alt: Order of a launch test: generate_test_description, start processes, ReadyToTest, active tests, shutdown, post-shutdown tests, results.

1. ``launch_test`` imports the file and calls ``generate_test_description()``.
2. ``launch`` starts the processes.
3. When the ``ReadyToTest`` action runs, the active tests start in a separate thread.
   If it does not run within 15 seconds, the test fails with ``Timed out waiting for processes to start up``.
   :doc:`tutorials` shows how to start the tests later, and how to wait longer.
4. When the active tests finish, ``launch`` shuts down and stops the processes that are still running.
   If all the processes exit before the active tests finish, the test fails with ``Processes under test stopped before tests completed``.
   :ref:`exit-by-themselves` explains how to avoid it.
5. The post-shutdown tests run with the recorded output and exit codes.

The tests receive these objects when a test method, ``setUp``, ``tearDown``, ``setUpClass`` or ``tearDownClass`` has an argument with the same name:

.. image:: images/data_flow.png
   :alt: What the tests can receive: proc_output, proc_info, test_args, launch_service, and the entries of the test context.

* ``proc_output``: the output of each process (:class:`~launch_testing.ActiveIoHandler` in active tests, :class:`~launch_testing.IoHandler` after shutdown).
* ``proc_info``: the start and exit events of each process (:class:`~launch_testing.ActiveProcInfoHandler` in active tests, :class:`~launch_testing.ProcInfoHandler` after shutdown).
* ``test_args``: a dictionary with the launch arguments given on the command line.
* ``launch_service``: the :class:`launch.LaunchService` running the test, only in active tests.
* Each entry of the dictionary returned by ``generate_test_description()``, and each argument of :func:`launch_testing.parametrize`.

Where to go next
----------------

* :doc:`tutorials`: checking output and exit codes, processes that exit by themselves, launch arguments, parametrized tests, starting the tests later, starting processes from a test, retries, reports, and colcon.
* :doc:`reference`: the ``launch_test`` command line and the public API.
* ``launch_testing_ros`` adds helpers for tests that talk to ROS nodes.
* ``launch_testing_ament_cmake`` provides ``add_launch_test()``, to run launch tests with ``colcon test``.
