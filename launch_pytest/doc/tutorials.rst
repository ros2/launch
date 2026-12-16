Tutorials
=========

Every example in this page is a complete test file.
Run it with ``python3 -m pytest -v <file>``.

.. contents:: Tutorials
   :local:
   :depth: 1

Kinds of tests
--------------

A test marked with ``@pytest.mark.launch(fixture=...)`` can be a function, a coroutine (``async def``), a generator or an async generator.
When it runs depends on its kind:

- Functions run while launch runs, in a worker thread.
- Coroutines run while launch runs, in the same event loop as launch.
- Functions and coroutines marked with ``shutdown=True`` run after launch has been shut down.
- Generators and async generators run until their ``yield`` while launch runs, and the rest after shutdown.
  ``shutdown=True`` is not allowed on them.

This file has one test of each kind.
They all share one launch, because the launch fixture has ``scope='module'``, and they record when they run:

.. code-block:: python

   import launch
   from launch.actions import ExecuteProcess
   import launch_pytest
   import pytest

   events = []


   @launch_pytest.fixture(scope='module')
   def launch_description():
       return launch.LaunchDescription([
           ExecuteProcess(cmd=['sleep', '60']),
           launch_pytest.actions.ReadyToTest(),
       ])


   @pytest.mark.launch(fixture=launch_description)
   def test_sync():
       events.append('test_sync: runs in a worker thread while launch runs')


   @pytest.mark.launch(fixture=launch_description)
   async def test_async():
       events.append('test_async: runs in the launch event loop while launch runs')


   @pytest.mark.launch(fixture=launch_description, shutdown=True)
   def test_after_shutdown():
       events.append('test_after_shutdown: runs after launch is shut down')


   @pytest.mark.launch(fixture=launch_description)
   def test_generator():
       events.append('test_generator: first part, while launch runs')
       yield
       events.append('test_generator: second part, after shutdown')


   @pytest.mark.launch(fixture=launch_description)
   async def test_async_generator():
       events.append('test_async_generator: first part, while launch runs')
       yield
       events.append('test_async_generator: second part, after shutdown')


   def test_print_order():
       print()
       print('\n'.join(events))

The plugin moves the shutdown tests after the other tests of the same launch fixture.
Generator tests appear twice in the list, once for each part:

.. code-block:: console

   $ python3 -m pytest -v test_kinds.py
   ...
   test_kinds.py::test_sync PASSED                                          [ 12%]
   test_kinds.py::test_async PASSED                                         [ 25%]
   test_kinds.py::test_generator PASSED                                     [ 37%]
   test_kinds.py::test_async_generator PASSED                               [ 50%]
   test_kinds.py::test_after_shutdown PASSED                                [ 62%]
   test_kinds.py::test_generator PASSED                                     [ 62%]
   test_kinds.py::test_async_generator PASSED                               [ 62%]
   test_kinds.py::test_print_order PASSED                                   [ 75%]

With ``-s``, ``test_print_order`` shows the order:

.. code-block:: text

   test_sync: runs in a worker thread while launch runs
   test_async: runs in the launch event loop while launch runs
   test_generator: first part, while launch runs
   test_async_generator: first part, while launch runs
   test_after_shutdown: runs after launch is shut down
   test_generator: second part, after shutdown
   test_async_generator: second part, after shutdown

Use coroutines when the test awaits the asynchronous helpers of :mod:`launch_pytest.tools.process`, and functions when it calls blocking code, like the ``_sync`` helpers or ``rclpy``.
A blocking call inside a coroutine stops the launch event loop, and launch stops handling its processes.

Fixture scopes
--------------

``@launch_pytest.fixture`` accepts the same arguments as ``@pytest.fixture``.
The ``scope`` decides how many tests share a launch:

.. image:: images/scopes.png
   :alt: With function scope each test starts and shuts down its own launch. With module scope all tests share one launch, and the shutdown tests run after it shuts down.

With the default ``scope='function'``, every test gets its own launch:

.. code-block:: python

   import launch
   from launch.actions import ExecuteProcess
   import launch_pytest
   import pytest

   launches = []


   @launch_pytest.fixture
   def launch_description():
       launches.append('started')
       return launch.LaunchDescription([ExecuteProcess(cmd=['sleep', '60'])])


   @pytest.mark.launch(fixture=launch_description)
   def test_one():
       assert len(launches) == 1


   @pytest.mark.launch(fixture=launch_description)
   def test_two():
       # A new launch was started for this test.
       assert len(launches) == 2

With ``scope='module'``, all the tests in the file share one launch:

.. code-block:: python

   import launch
   from launch.actions import ExecuteProcess
   import launch_pytest
   import pytest

   launches = []


   @launch_pytest.fixture(scope='module')
   def launch_description():
       launches.append('started')
       return launch.LaunchDescription([ExecuteProcess(cmd=['sleep', '60'])])


   @pytest.mark.launch(fixture=launch_description)
   def test_one():
       assert len(launches) == 1


   @pytest.mark.launch(fixture=launch_description)
   def test_two():
       # Both tests share the same launch.
       assert len(launches) == 1

.. code-block:: console

   $ python3 -m pytest -v test_function_scope.py test_module_scope.py
   ...
   test_function_scope.py::test_one PASSED                                  [ 25%]
   test_function_scope.py::test_two PASSED                                  [ 50%]
   test_module_scope.py::test_one PASSED                                    [ 75%]
   test_module_scope.py::test_two PASSED                                    [100%]

With function scope, a ``shutdown=True`` test also gets its own launch, which is shut down right before the test runs.
To check the end of a launch that the active tests have used, use a generator test or a wider scope.

Keep these rules, which the plugin does not check:

- Don't mix launch fixtures of module scope with launch fixtures of class or function scope in the same file.
- Don't use a scope wider than ``module``.
- Use one launch fixture per test.

Parameters and extra values
^^^^^^^^^^^^^^^^^^^^^^^^^^^

A launch fixture can be parametrized like any pytest fixture.
It can also return a tuple whose first item is the launch description; the tests receive the whole tuple when they ask for the fixture by name.
This is useful to give the tests the actions to check:

.. code-block:: python

   import launch
   from launch.actions import ExecuteProcess
   import launch_pytest
   from launch_pytest.tools import process as process_tools
   import pytest


   @launch_pytest.fixture(params=['hello', 'bye'])
   def launch_description(request):
       word = request.param
       proc = ExecuteProcess(cmd=['echo', word], cached_output=True)
       ld = launch.LaunchDescription([proc, launch_pytest.actions.ReadyToTest()])
       return ld, {'proc': proc, 'word': word}


   @pytest.mark.launch(fixture=launch_description)
   def test_prints_word(launch_description, launch_context):
       _, extra = launch_description

       def prints_word(output):
           assert output.strip() == extra['word']
       process_tools.assert_output_sync(launch_context, extra['proc'], prints_word, timeout=5)

The launch runs once per parameter:

.. code-block:: console

   $ python3 -m pytest -v test_params.py
   ...
   test_params.py::test_prints_word[hello] PASSED                           [ 50%]
   test_params.py::test_prints_word[bye] PASSED                             [100%]

Waiting for processes
---------------------

:mod:`launch_pytest.tools.process` has helpers to wait for a process to start, print something, or exit.
Each helper has an async version to ``await`` in coroutines, and a ``_sync`` version for functions:

- ``wait_for_start`` and ``wait_for_exit`` wait for the process to start or exit.
  If it has already happened, they return ``True`` right away.
- ``wait_for_output`` and ``wait_for_stderr`` call a function with everything the process has printed so far, until it returns ``True``.
- ``assert_output`` and ``assert_stderr`` call a function with everything the process has printed so far, until it doesn't raise ``AssertionError``.
  The function can also return ``False`` to fail.
  When the time is over, the last ``AssertionError`` is raised, so pytest shows what didn't match.

The ``wait_*`` helpers return ``True`` if it happened before the timeout, and ``False`` if not.
Without a ``timeout`` in seconds they wait as long as it takes, so give them one to keep a test from hanging.
The process needs ``cached_output=True`` to read its output.

This test starts a script that prints ``loading`` and ``ready``, warns on stderr, and exits with code 3.
The same checks are written once with the async helpers and once with the sync ones:

.. code-block:: python

   import sys

   import launch
   from launch.actions import ExecuteProcess
   import launch_pytest
   from launch_pytest.tools import process as process_tools
   import pytest

   SCRIPT = """
   import sys, time
   print('loading', flush=True)
   time.sleep(0.5)
   print('ready', flush=True)
   print('low battery', file=sys.stderr, flush=True)
   time.sleep(0.5)
   sys.exit(3)
   """


   @pytest.fixture
   def robot():
       return ExecuteProcess(
           cmd=[sys.executable, '-c', SCRIPT],
           cached_output=True,
       )


   @launch_pytest.fixture
   def launch_description(robot):
       return launch.LaunchDescription([robot])


   @pytest.mark.launch(fixture=launch_description)
   async def test_robot_async(robot, launch_context):
       assert await process_tools.wait_for_start(launch_context, robot, timeout=5)

       def is_ready(output):
           return 'ready' in output.splitlines()
       assert await process_tools.wait_for_output(launch_context, robot, is_ready, timeout=5)

       def has_warning(stderr):
           assert 'low battery' in stderr
       await process_tools.assert_stderr(launch_context, robot, has_warning, timeout=5)

       assert await process_tools.wait_for_exit(launch_context, robot, timeout=5)
       assert robot.return_code == 3


   @pytest.mark.launch(fixture=launch_description)
   def test_robot_sync(robot, launch_context):
       assert process_tools.wait_for_start_sync(launch_context, robot, timeout=5)

       def is_ready(output):
           return 'ready' in output.splitlines()
       assert process_tools.wait_for_output_sync(launch_context, robot, is_ready, timeout=5)

       def has_warning(stderr):
           assert 'low battery' in stderr
       process_tools.assert_stderr_sync(launch_context, robot, has_warning, timeout=5)

       assert process_tools.wait_for_exit_sync(launch_context, robot, timeout=5)
       assert robot.return_code == 3

.. code-block:: console

   $ python3 -m pytest -v test_process_tools.py
   ...
   test_process_tools.py::test_robot_async PASSED                           [ 50%]
   test_process_tools.py::test_robot_sync PASSED                            [100%]

Choosing when the tests start
-----------------------------

The tests start when the :class:`~launch_testing.actions.ReadyToTest` action executes.
It doesn't have to be at the end of the launch description: it can be inside other actions, like :class:`launch.actions.TimerAction` or an event handler.
This launch description starts the tests when the server process has started:

.. code-block:: python

   import launch
   from launch.actions import ExecuteProcess
   from launch.actions import RegisterEventHandler
   from launch.event_handlers import OnProcessStart
   import launch_pytest
   import pytest


   @pytest.fixture
   def server():
       return ExecuteProcess(cmd=['sleep', '60'])


   @launch_pytest.fixture
   def launch_description(server):
       return launch.LaunchDescription([
           server,
           RegisterEventHandler(OnProcessStart(
               target_action=server,
               on_start=[launch_pytest.actions.ReadyToTest()],
           )),
       ])


   @pytest.mark.launch(fixture=launch_description)
   def test_server_is_running(server):
       assert server.process_details is not None
       print('server pid is', server.process_details['pid'] > 0)

The plugin looks for ``ReadyToTest`` inside the actions of the launch description, but not inside actions returned by functions, like an ``OnProcessIO`` callback.
There must be only one ``ReadyToTest``.
With two, the tests fail with:

.. code-block:: text

   RuntimeError: launch_pytest fixtures must return a LaunchDescription containing only one ReadyToTest action

Launches that end by themselves
-------------------------------

By default the plugin shuts launch down after the active tests, and processes that are still running are stopped.
To test a process that ends by itself, use ``auto_shutdown=False``, and launch ends when all its processes have exited:

.. code-block:: python

   import launch
   from launch.actions import ExecuteProcess
   import launch_pytest
   import pytest


   @pytest.fixture
   def job():
       return ExecuteProcess(
           cmd=['sh', '-c', 'sleep 1; echo done'],
           cached_output=True,
       )


   @launch_pytest.fixture(auto_shutdown=False)
   def launch_description(job):
       return launch.LaunchDescription([job])


   @pytest.mark.launch(fixture=launch_description, shutdown=True)
   def test_job_finished(job):
       assert job.return_code == 0
       assert job.get_stdout() == 'done\n'

.. code-block:: console

   $ python3 -m pytest -v test_batch_job.py
   ...
   test_batch_job.py::test_job_finished PASSED                              [100%]

Without ``auto_shutdown=False`` the job is stopped with ``SIGINT`` before it finishes, and the test fails:

.. code-block:: text

   E       assert -2 == 0
   E        +  where -2 = <launch.actions.execute_process.ExecuteProcess object at 0x76a345b7cad0>.return_code

With ``auto_shutdown=False``, make sure the launch ends: if a process keeps running, the test waits forever.

Testing ROS 2 nodes
-------------------

A ``launch_ros.actions.Node`` is a process too, so the same helpers work with it.
This test starts the ``talker`` from ``demo_nodes_cpp``.
The first test reads its log, and the second one subscribes to the topic it publishes:

.. code-block:: python

   import threading

   import launch
   import launch_pytest
   from launch_pytest.tools import process as process_tools
   import launch_ros.actions
   import pytest
   import rclpy
   from std_msgs.msg import String


   @pytest.fixture
   def talker():
       return launch_ros.actions.Node(
           package='demo_nodes_cpp',
           executable='talker',
           cached_output=True,
       )


   @launch_pytest.fixture
   def launch_description(talker):
       return launch.LaunchDescription([talker])


   @pytest.mark.launch(fixture=launch_description)
   def test_talker_logs(talker, launch_context):
       def published(text):
           assert 'Publishing: \'Hello World: 1\'' in text
       process_tools.assert_stderr_sync(launch_context, talker, published, timeout=10)


   @pytest.mark.launch(fixture=launch_description)
   def test_talker_publishes(talker):
       received = threading.Event()
       with rclpy.init():
           node = rclpy.create_node('test_listener')
           node.create_subscription(String, 'chatter', lambda msg: received.set(), 10)
           executor = rclpy.executors.SingleThreadedExecutor()
           executor.add_node(node)
           end = 10
           while not received.is_set() and end > 0:
               executor.spin_once(timeout_sec=0.5)
               end -= 0.5
           node.destroy_node()
       assert received.is_set()

ROS 2 nodes write their log to stderr, so the first test uses ``assert_stderr_sync``.
The second test is a function, not a coroutine, because ``rclpy`` blocks while it spins.

.. code-block:: console

   $ python3 -m pytest -v test_talker.py
   ...
   test_talker.py::test_talker_logs PASSED                                  [ 50%]
   test_talker.py::test_talker_publishes PASSED                             [100%]

Use a different ``ROS_DOMAIN_ID`` for tests that run at the same time, so they don't see each other's topics.
