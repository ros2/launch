Tutorials
=========

These tutorials extend ``my_package`` from :doc:`getting_started`.
Each one adds an ``add_launch_test()`` call inside the ``if(BUILD_TESTING)`` block of ``CMakeLists.txt``.
After changing ``CMakeLists.txt``, build and test again:

.. code-block:: console

   $ colcon build --packages-select my_package
   $ colcon test --packages-select my_package

The outputs below come from ``ctest``, run in ``build/my_package``.
``ctest -V`` also shows the command of each test and its output.

Passing arguments and environment variables
-------------------------------------------

The same test file can run several times with different arguments.
``test/test_greeter_args.py`` declares a ``name`` launch argument, passes it to ``greeter``, and expects the greeting to come from the ``GREETING`` environment variable, which ``greeter`` reads:

.. code-block:: python

   import unittest

   import launch
   import launch.actions
   import launch.substitutions
   import launch_testing.actions
   import launch_testing.asserts
   import launch_testing.markers
   import pytest


   @pytest.mark.launch_test
   @launch_testing.markers.keep_alive
   def generate_test_description():
       greeter = launch.actions.ExecuteProcess(
           cmd=[
               launch.substitutions.LaunchConfiguration('greeter'),
               launch.substitutions.LaunchConfiguration('name'),
           ],
           output='screen',
       )
       return launch.LaunchDescription([
           launch.actions.DeclareLaunchArgument('greeter'),
           launch.actions.DeclareLaunchArgument('name', default_value='world'),
           greeter,
           launch_testing.actions.ReadyToTest(),
       ]), {'greeter': greeter}


   class TestGreeterOutput(unittest.TestCase):

       def test_says_hola(self, proc_output, greeter):
           proc_output.assertWaitFor('Hola, Alice!', process=greeter, timeout=5, stream='stdout')

Register it with two launch arguments, an environment variable and its own name:

.. code-block:: cmake

   add_launch_test(
     test/test_greeter_args.py
     TARGET greeter_alice
     ENV GREETING=Hola
     ARGS "greeter:=$<TARGET_FILE:greeter>" "name:=Alice"
     LABELS "launch_test;greeter"
   )

- ``ARGS`` takes any number of ``name:=value`` launch arguments.
  Generator expressions such as ``$<TARGET_FILE:greeter>`` are expanded at build time.
- ``ENV`` sets environment variables for the test and for the processes that it starts.
  ``APPEND_ENV`` appends to a variable instead, with ``:`` as the separator, which is useful for paths.
- ``TARGET`` names the test, and its result files.
  It is needed to register the same file more than once: two tests with the same name stop the CMake configuration with ``add_test given test NAME "test_test_greeter_args.py" which already exists``.

Write ``ARGS`` and ``LABELS`` after the other arguments.
They take a list of values, so everything that follows them is added to that list.

``ctest -V -R greeter_alice`` shows the command that runs the test, with the environment that ``run_test.py`` adds before it runs ``launch_testing``:

.. code-block:: text

   -- run_test.py: extra environment variables:
    - GREETING=Hola
    - PYTHONDONTWRITEBYTECODE=1
   -- run_test.py: invoking following command in '.../build/my_package':
    - /usr/bin/python3 -m launch_testing.launch_test .../src/my_package/test/test_greeter_args.py greeter:=.../build/my_package/greeter name:=Alice --junit-xml=.../build/my_package/test_results/my_package/greeter_alice.xunit.xml --package-name=my_package --test-name=greeter_alice
   ...
   [greeter-1] Hola, Alice!

The result file is ``build/my_package/test_results/my_package/greeter_alice.xunit.xml``.

Running a subset of the tests
-----------------------------

Every launch test gets the CTest label ``launch_test``.
``LABELS`` replaces it with your own list, so keep ``launch_test`` in the list if you still want to select the test with it.
In the example above, ``greeter_alice`` has the labels ``launch_test`` and ``greeter``.

Pass CTest options to ``colcon test`` with ``--ctest-args``.
``-L`` selects tests by label, and ``-R`` by name, both as regular expressions:

.. code-block:: console

   $ colcon test --packages-select my_package --ctest-args -L greeter
   $ colcon test --packages-select my_package --ctest-args -R greeter_alice

Or from the build directory of the package:

.. code-block:: console

   $ cd build/my_package
   $ ctest -N -L launch_test
   Test project .../build/my_package
     Test #1: test_test_greeter.py
     Test #2: greeter_alice

   Total Tests: 2

``ctest -N`` lists the tests without running them.

Setting a timeout
-----------------

A launch test that waits for something that never happens can block for a long time.
``TIMEOUT`` sets how many seconds CTest lets the test run before it stops it.
The default is 60.

``test/test_slow.py`` waits up to 30 seconds for output that never comes:

.. code-block:: python

   import unittest

   import launch
   import launch.actions
   import launch_testing.actions
   import pytest


   @pytest.mark.launch_test
   def generate_test_description():
       return launch.LaunchDescription([
           launch.actions.ExecuteProcess(cmd=['sleep', '60']),
           launch_testing.actions.ReadyToTest(),
       ])


   class TestSlow(unittest.TestCase):

       def test_waits_forever(self, proc_output):
           proc_output.assertWaitFor('never printed', timeout=30, stream='stdout')

With ``TIMEOUT 5``, CTest stops it after 5 seconds:

.. code-block:: cmake

   add_launch_test(
     test/test_slow.py
     TIMEOUT 5
   )

.. code-block:: console

   $ ctest -R test_slow
   ...
   1/1 Test #3: test_test_slow.py ................***Timeout   5.02 sec

CTest stops the test and the processes that it started, so no ``sleep`` process is left behind.
Because the test did not finish, the result file only says that the result is missing:

.. code-block:: xml

   <testsuite name="my_package" tests="1" failures="0" time="0.000" errors="1" skipped="0">
     <testcase classname="my_package" name="test_test_slow.py.xunit.missing_result" time="0.000">
       <error message="The test did not generate a result file."/>
     </testcase>
   </testsuite>

The output up to the timeout is still in ``build/my_package/launch_test/test_test_slow.py.txt``.

Working directory, skipping and the Python interpreter
------------------------------------------------------

``test/test_cwd.py`` has no processes and prints the directory it runs in and the ``MY_PATH`` environment variable:

.. code-block:: python

   import os
   import unittest

   import launch
   import launch_testing.actions
   import launch_testing.markers
   import pytest


   @pytest.mark.launch_test
   @launch_testing.markers.keep_alive
   def generate_test_description():
       return launch.LaunchDescription([launch_testing.actions.ReadyToTest()])


   class TestCwd(unittest.TestCase):

       def test_cwd(self):
           print('cwd:', os.getcwd())
           print('MY_PATH:', os.environ.get('MY_PATH'))

By default, the test runs in the build directory of the package and inherits the environment of ``colcon test`` or ``ctest``:

.. code-block:: cmake

   add_launch_test(test/test_cwd.py
     TARGET cwd_default)

.. code-block:: console

   $ MY_PATH=/opt/base ctest -V -R cwd_default
   ...
   4: cwd: .../build/my_package
   4: MY_PATH: /opt/base

The other arguments of ``add_launch_test()`` change how the test runs:

.. code-block:: cmake

   add_launch_test(test/test_cwd.py
     TARGET cwd_custom
     WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test"
     APPEND_ENV MY_PATH=/opt/extra
     PYTHON_EXECUTABLE /usr/bin/python3
     RUNNER_MODULE my_runner)

.. code-block:: console

   $ MY_PATH=/opt/base ctest -V -R cwd_custom
   ...
   5:  - /usr/bin/python3 -m my_runner .../src/my_package/test/test_cwd.py --junit-xml=... --package-name=my_package --test-name=cwd_custom
   5: my_runner: running .../src/my_package/test/test_cwd.py
   ...
   5: cwd: .../src/my_package/test
   5: MY_PATH: /opt/base:/opt/extra

- ``WORKING_DIRECTORY`` changes the directory that the test runs in.
- ``APPEND_ENV`` appended ``/opt/extra`` to the ``MY_PATH`` that the test inherited.
- ``PYTHON_EXECUTABLE`` is the Python interpreter that runs the test.
  It defaults to the ``Python3_EXECUTABLE`` that CMake found.
- ``RUNNER_MODULE`` is the Python module that runs the test file, ``launch_testing.launch_test`` by default.
  The module must accept the same command line, and Python must be able to import it.
  Here ``my_runner`` is ``test/my_runner.py``, which Python finds because the test runs in ``test/``:

  .. code-block:: python

     import sys

     from launch_testing.launch_test import main

     print('my_runner: running', sys.argv[1])
     sys.exit(main())

``SKIP_TEST`` registers the test but does not run it:

.. code-block:: cmake

   add_launch_test(test/test_cwd.py
     TARGET cwd_skipped
     SKIP_TEST)

.. code-block:: console

   $ ctest -R cwd_skipped
   ...
   1/1 Test #6: cwd_skipped ......................***Skipped   0.04 sec

``colcon test-result`` counts it as skipped:

.. code-block:: text

   build/my_package/test_results/my_package/cwd_skipped.xunit.xml: 1 test, 0 errors, 0 failures, 1 skipped

Test files outside the package
------------------------------

The test file can be anywhere, for example a file generated with ``configure_file()`` in the build directory, or a test installed by another package.
For a file in the build directory, the target name is its path relative to the build directory, ``generated_test.py`` in this example.
For a file outside the package, it is the whole absolute path with ``/`` replaced by ``_``, so pass a ``TARGET``:

.. code-block:: cmake

   configure_file(test/test_greeter.py generated_test.py COPYONLY)
   add_launch_test(
     "${CMAKE_CURRENT_BINARY_DIR}/generated_test.py"
     TARGET generated_test
     ARGS "greeter:=$<TARGET_FILE:greeter>"
   )

A relative path that does not exist stops the CMake configuration:

.. code-block:: text

   CMake Error at .../add_launch_test.cmake:75 (message):
     Can't find launch test file "test/missing.py"
