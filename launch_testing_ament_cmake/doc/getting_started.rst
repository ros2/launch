Getting started
===============

``launch_testing_ament_cmake`` provides the CMake function ``add_launch_test()``.
It registers a `launch_testing <https://docs.ros.org/en/rolling/p/launch_testing/>`__ test as a CTest test of an ``ament_cmake`` package, so it runs with ``colcon test`` together with the other tests of the package.

A launch test is a Python file that starts processes with ``launch`` and checks them with ``unittest`` test cases.
This guide adds one to a package that builds a small C++ program, and checks what the program prints and how it exits.

.. image:: images/test_flow.png
   :alt: add_launch_test creates a CTest test. When it runs, run_test.py calls launch_testing, which writes an xunit result file that colcon test-result reads.

The package
-----------

The package ``my_package`` has this layout:

.. code-block:: text

   my_package/
   ├── CMakeLists.txt
   ├── package.xml
   ├── src/
   │   └── greeter.cpp
   └── test/
       └── test_greeter.py

``src/greeter.cpp`` prints a greeting for the name it receives as its first argument.
The greeting is ``Hello`` unless the ``GREETING`` environment variable sets another one:

.. code-block:: cpp

   #include <cstdlib>
   #include <iostream>
   #include <string>

   int main(int argc, char ** argv)
   {
     const char * greeting = std::getenv("GREETING");
     std::string name = argc > 1 ? argv[1] : "world";
     std::cout << (greeting ? greeting : "Hello") << ", " << name << "!" << std::endl;
     return 0;
   }

Add ``launch_testing_ament_cmake`` as a test dependency in ``package.xml``, together with the Python packages that the test imports:

.. code-block:: xml

   <?xml version="1.0"?>
   <?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
   <package format="3">
     <name>my_package</name>
     <version>0.0.1</version>
     <description>Example package with launch tests</description>
     <maintainer email="you@example.com">You</maintainer>
     <license>Apache-2.0</license>

     <buildtool_depend>ament_cmake</buildtool_depend>

     <test_depend>launch</test_depend>
     <test_depend>launch_testing</test_depend>
     <test_depend>launch_testing_ament_cmake</test_depend>

     <export>
       <build_type>ament_cmake</build_type>
     </export>
   </package>

The launch test
---------------

``test/test_greeter.py`` starts ``greeter`` with the argument ``ROS``.
The path of the program comes from the ``greeter`` launch argument, so the test does not need to know where CMake puts the binary.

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
           cmd=[launch.substitutions.LaunchConfiguration('greeter'), 'ROS'],
           output='screen',
       )
       return launch.LaunchDescription([
           launch.actions.DeclareLaunchArgument('greeter'),
           greeter,
           launch_testing.actions.ReadyToTest(),
       ]), {'greeter': greeter}


   class TestGreeterOutput(unittest.TestCase):

       def test_says_hello(self, proc_output, greeter):
           proc_output.assertWaitFor('Hello, ROS!', process=greeter, timeout=5, stream='stdout')


   @launch_testing.post_shutdown_test()
   class TestGreeterExit(unittest.TestCase):

       def test_exit_code(self, proc_info):
           launch_testing.asserts.assertExitCodes(proc_info)

- ``generate_test_description()`` returns the launch description to run, and a dictionary of objects that the tests can receive as arguments, here the ``greeter`` action.
- ``ReadyToTest()`` tells ``launch_testing`` when to start the tests in ``TestGreeterOutput``.
  They run while the processes are running.
- ``@launch_testing.markers.keep_alive`` keeps launch running after ``greeter`` exits.
  Without it, ``greeter`` finishes before the test can read its output, and the test fails with ``Processes under test stopped before tests completed``.
- ``assertWaitFor()`` looks for the text in ``stderr`` unless you pass ``stream``.
  ``greeter`` prints to ``stdout``, so the test passes ``stream='stdout'``.
- The tests in ``TestGreeterExit`` run after launch shuts down.
  ``assertExitCodes()`` checks that every process exited with code 0.

See the `launch_testing documentation <https://docs.ros.org/en/rolling/p/launch_testing/>`__ for everything a launch test can do.

Registering the test
--------------------

In ``CMakeLists.txt``, find ``launch_testing_ament_cmake`` inside ``if(BUILD_TESTING)`` and call ``add_launch_test()`` with the path of the test file, relative to the directory of the ``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(my_package)

   find_package(ament_cmake REQUIRED)

   add_executable(greeter src/greeter.cpp)
   install(TARGETS greeter DESTINATION lib/${PROJECT_NAME})

   if(BUILD_TESTING)
     find_package(launch_testing_ament_cmake REQUIRED)
     add_launch_test(
       test/test_greeter.py
       ARGS "greeter:=$<TARGET_FILE:greeter>"
     )
   endif()

   ament_package()

``ARGS`` passes launch arguments to the test.
``$<TARGET_FILE:greeter>`` is a CMake generator expression that expands to the path of the ``greeter`` binary in the build directory, so the test runs the program that was just built, without installing it.

Building and running the test
-----------------------------

From the root of the workspace, build the package:

.. code-block:: console

   $ colcon build --packages-select my_package

Run its tests:

.. code-block:: console

   $ colcon test --packages-select my_package
   Starting >>> my_package
   Finished <<< my_package [0.23s]

   Summary: 1 package finished [0.33s]

Show the results:

.. code-block:: console

   $ colcon test-result --all
   build/my_package/Testing/20261216-1604/Test.xml: 1 test, 0 errors, 0 failures, 0 skipped
   build/my_package/test_results/my_package/test_test_greeter.py.xunit.xml: 2 tests, 0 errors, 0 failures, 0 skipped

   Summary: 3 tests, 0 errors, 0 failures, 0 skipped

``Test.xml`` is the CTest summary, with one entry for the CTest test.
The ``.xunit.xml`` file has one entry for each test method of the launch test.

Where the results go
--------------------

Each ``add_launch_test()`` creates one CTest test.
Its name, called the target, is the path of the test file relative to the package, with ``/`` replaced by ``_``.
``test/test_greeter.py`` becomes ``test_test_greeter.py``.
For that target, the test writes these files in the build directory of the package:

``build/my_package/test_results/my_package/test_test_greeter.py.xunit.xml``
   The JUnit result written by ``launch_testing``.
   ``colcon test-result`` and CI systems read it.

``build/my_package/launch_test/test_test_greeter.py.txt``
   Everything the test printed, including the output of the processes.
   It is the first place to look when a test fails.

The result file has one ``testcase`` element per test method:

.. code-block:: xml

   <testsuites name="my_package.test_greeter" tests="2" failures="0" errors="0" time="0.004">
     <testsuite name="my_package.test_greeter.launch_tests" tests="2" failures="0" errors="0" skipped="0" time="0.004">
       <testcase classname="my_package.TestGreeterOutput__test_test_greeter_py" name="test_says_hello" time="0.003" />
       <testcase classname="my_package.TestGreeterExit__test_test_greeter_py" name="test_exit_code" time="0.0" />
     </testsuite>
   </testsuites>

You can also run the tests with ``ctest`` from the build directory of the package.
``--output-on-failure`` prints the output of the tests that fail:

.. code-block:: console

   $ cd build/my_package
   $ ctest --output-on-failure
   Test project .../build/my_package
       Start 1: test_test_greeter.py
   1/1 Test #1: test_test_greeter.py .............   Passed    0.19 sec

   100% tests passed, 0 tests failed out of 1

   Label Time Summary:
   launch_test    =   0.19 sec*proc (1 test)

   Total Test time (real) =   0.19 sec

Launch tests in ``ament_python`` packages
-----------------------------------------

``ament_python`` packages do not need this package.
``colcon test`` runs their tests with ``pytest``, and the ``launch_testing`` plugin for ``pytest`` runs every file in ``test/`` whose name starts with ``test_`` and that has a function marked with ``@pytest.mark.launch_test``.
Declare ``pytest`` in ``setup.py`` so that ``colcon`` uses it:

.. code-block:: python

   from setuptools import setup

   setup(
       name='my_py_package',
       version='0.0.1',
       packages=['my_py_package'],
       data_files=[
           ('share/ament_index/resource_index/packages', ['resource/my_py_package']),
           ('share/my_py_package', ['package.xml']),
       ],
       extras_require={'test': ['pytest']},
   )

The results of all the tests of the package then go to ``build/my_py_package/pytest.xml``:

.. code-block:: console

   $ colcon test --packages-select my_py_package
   $ colcon test-result --all
   build/my_py_package/pytest.xml: 1 test, 0 errors, 0 failures, 0 skipped

   Summary: 1 test, 0 errors, 0 failures, 0 skipped

Where to go next
----------------

- :doc:`tutorials` shows how to pass arguments, set environment variables, name the tests, filter them with labels and set timeouts.
- :doc:`reference` lists the arguments of ``add_launch_test()`` and the files that each test writes.
