Getting started
===============

``launch_pytest`` is a `pytest <https://docs.pytest.org>`_ plugin to write integration tests that start processes with `launch <https://docs.ros.org/en/rolling/p/launch/>`_.
A test can check the output of the processes while they run, and their exit codes after they stop.

The plugin is registered with pytest when the package is installed, so there is nothing to import or configure to enable it.
You can check that pytest finds it in the ``plugins:`` line that pytest prints when it starts:

.. code-block:: text

   plugins: launch_testing-3.10.1, ..., launch_pytest-3.11.0, ...

A first test
------------

This test starts ``echo hello world`` and checks what it prints and how it exits.
Save it as ``test_hello.py``:

.. code-block:: python

   import launch
   from launch.actions import ExecuteProcess
   import launch_pytest
   from launch_pytest.tools import process as process_tools
   import pytest


   @pytest.fixture
   def hello_proc():
       return ExecuteProcess(
           cmd=['echo', 'hello world'],
           cached_output=True,
       )


   @launch_pytest.fixture
   def launch_description(hello_proc):
       return launch.LaunchDescription([
           hello_proc,
           launch_pytest.actions.ReadyToTest(),
       ])


   @pytest.mark.launch(fixture=launch_description)
   def test_says_hello(hello_proc, launch_context):
       def validate_output(output):
           assert output.splitlines() == ['hello world']
       process_tools.assert_output_sync(
           launch_context, hello_proc, validate_output, timeout=5)
       yield
       # Launch has been shut down at this point.
       assert hello_proc.return_code == 0

There are three parts:

- ``hello_proc`` is a normal pytest fixture with the process to start.
  It is a separate fixture so that both the launch description and the test can use the same action.
  ``cached_output=True`` keeps the output of the process, so the test can read it.
- ``launch_description`` is a *launch fixture*, made with :func:`@launch_pytest.fixture <launch_pytest.fixture.fixture>`.
  It returns the :class:`launch.LaunchDescription` to run.
  :class:`~launch_testing.actions.ReadyToTest` marks the moment when the tests can start.
- ``test_says_hello`` is marked with ``@pytest.mark.launch(fixture=launch_description)``, so it runs while that launch description is running.
  The code before ``yield`` runs while the process is running.
  The code after ``yield`` runs once launch has been shut down, when the exit code is known.

:func:`~launch_pytest.tools.process.assert_output_sync` waits until ``validate_output`` stops raising ``AssertionError`` (or returning ``False``), or until the timeout.
If the timeout expires, the last ``AssertionError`` makes the test fail.
The ``launch_context`` argument is a fixture that the plugin provides.

Run the test with pytest:

.. code-block:: console

   $ python3 -m pytest -v test_hello.py
   ============================= test session starts ==============================
   ...
   collecting ... collected 1 item

   test_hello.py::test_says_hello PASSED                                    [100%]
   ...
   ======================== 1 passed, 3 warnings in 0.02s =========================

How a launch test runs
----------------------

.. image:: images/test_lifecycle.png
   :alt: The launch fixture returns a launch description, launch runs it, ReadyToTest starts the active tests, then launch shuts down and the shutdown tests run.

1. pytest calls the launch fixture, and the plugin starts a :class:`launch.LaunchService` with the launch description it returns.
2. When the :class:`~launch_testing.actions.ReadyToTest` action executes, the tests start.
   If the launch description has no ``ReadyToTest``, one is added at the end.
3. *Active tests* run while launch runs.
4. Launch is shut down.
   By default the plugin shuts it down after the active tests.
5. *Shutdown tests* run: tests marked with ``shutdown=True``, and the code after ``yield`` in generator tests.

:doc:`tutorials` explains each kind of test, the fixture scopes and the helpers to wait for processes.

Adding the tests to a package
-----------------------------

Put the test files in the ``test`` folder of the package, and add ``launch_pytest`` as a test dependency.
``colcon test`` runs them like any other pytest test.

In an ``ament_python`` package, ``package.xml`` lists the test dependencies:

.. code-block:: xml

   <?xml version="1.0"?>
   <?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
   <package format="3">
     <name>my_py_pkg</name>
     <version>0.0.0</version>
     <description>Example package with launch_pytest tests</description>
     <maintainer email="you@example.com">You</maintainer>
     <license>Apache-2.0</license>

     <test_depend>launch</test_depend>
     <test_depend>launch_pytest</test_depend>
     <test_depend>python3-pytest</test_depend>

     <export>
       <build_type>ament_python</build_type>
     </export>
   </package>

and ``setup.py`` declares pytest as the test runner:

.. code-block:: python

   from setuptools import find_packages
   from setuptools import setup

   package_name = 'my_py_pkg'

   setup(
       name=package_name,
       version='0.0.0',
       packages=find_packages(exclude=['test']),
       data_files=[
           ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
           ('share/' + package_name, ['package.xml']),
       ],
       install_requires=['setuptools'],
       zip_safe=True,
       extras_require={'test': ['pytest']},
   )

In an ``ament_cmake`` package, add the test with ``ament_add_pytest_test`` in ``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(my_cmake_pkg)

   find_package(ament_cmake REQUIRED)

   if(BUILD_TESTING)
     find_package(ament_cmake_pytest REQUIRED)
     ament_add_pytest_test(test_hello test/test_hello.py TIMEOUT 60)
   endif()

   ament_package()

with these dependencies in ``package.xml``:

.. code-block:: xml

   <test_depend>ament_cmake_pytest</test_depend>
   <test_depend>launch</test_depend>
   <test_depend>launch_pytest</test_depend>

Then build, test and look at the results:

.. code-block:: console

   $ colcon build
   $ colcon test
   $ colcon test-result --all
   build/my_cmake_pkg/Testing/20261216-1602/Test.xml: 1 test, 0 errors, 0 failures, 0 skipped
   build/my_cmake_pkg/test_results/my_cmake_pkg/test_hello.xunit.xml: 1 test, 0 errors, 0 failures, 0 skipped
   build/my_py_pkg/pytest.xml: 1 test, 0 errors, 0 failures, 0 skipped

   Summary: 3 tests, 0 errors, 0 failures, 0 skipped

launch_pytest or launch_testing?
--------------------------------

Both packages test processes started with launch.
`launch_testing <https://docs.ros.org/en/rolling/p/launch_testing/>`_ came first: a test file has a ``generate_test_description()`` function and ``unittest.TestCase`` classes, and runs with the ``launch_test`` command or ``add_launch_test()`` in CMake.
``launch_pytest`` does the same with plain pytest:

.. list-table::
   :header-rows: 1

   * -
     - launch_testing
     - launch_pytest
   * - Tests
     - ``unittest.TestCase`` classes
     - pytest functions
   * - Launch description
     - ``generate_test_description()``
     - ``@launch_pytest.fixture``
   * - After shutdown
     - ``@post_shutdown_test()`` classes
     - ``shutdown=True`` or ``yield``
   * - Async tests
     - No
     - Yes
   * - Runner
     - ``launch_test``, ``add_launch_test()``
     - ``pytest``, ``ament_add_pytest_test()``

With ``launch_pytest`` you can also use pytest features directly: fixtures, parametrization, ``-k`` to select tests, and ``skip``/``xfail`` marks.
The :class:`~launch_testing.actions.ReadyToTest` action is the same in both packages.

Where to go next
----------------

- :doc:`tutorials`: the kinds of tests, fixture scopes, waiting for output, and testing ROS 2 nodes.
- :doc:`reference`: every fixture, mark option and helper function.
- The `launch documentation <https://docs.ros.org/en/rolling/p/launch/>`_ explains how to write launch descriptions.
