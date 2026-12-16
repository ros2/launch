Reference
=========

``add_launch_test()``
---------------------

.. code-block:: text

   find_package(launch_testing_ament_cmake REQUIRED)

   add_launch_test(<filename>
     [TARGET <name>]
     [TIMEOUT <seconds>]
     [PYTHON_EXECUTABLE <path>]
     [RUNNER_MODULE <module>]
     [<ament_add_test() options>...]
     [ARGS <name:=value>...]
     [LABELS <label>...])

Registers the launch test in ``<filename>`` as a CTest test.
A relative ``<filename>`` is relative to ``CMAKE_CURRENT_SOURCE_DIR``.
Call it inside ``if(BUILD_TESTING)``.

Arguments of ``add_launch_test()``:

.. list-table::
   :header-rows: 1
   :widths: 25 45 30

   * - Argument
     - Meaning
     - Default
   * - ``TARGET``
     - Name of the test and its result files.
     - Path of the file, ``/`` as ``_``
   * - ``TIMEOUT``
     - Seconds before CTest stops the test.
     - ``60``
   * - ``PYTHON_EXECUTABLE``
     - Python interpreter that runs the test.
     - ``${Python3_EXECUTABLE}``
   * - ``RUNNER_MODULE``
     - Module run with ``python -m``.
     - ``launch_testing.launch_test``
   * - ``ARGS``
     - Launch arguments, ``name:=value``.
     - None
   * - ``LABELS``
     - CTest labels, replaces the default.
     - ``launch_test``

The default ``TARGET`` is the path of the file relative to the source or build directory of the package, with ``/`` replaced by ``_``.
For a file outside both, it is the absolute path with ``/`` replaced by ``_``.

Other arguments go to ``ament_add_test()`` from ``ament_cmake_test``.
The ones useful for launch tests are:

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Argument
     - Meaning
   * - ``ENV <VAR=value>...``
     - Sets environment variables.
   * - ``APPEND_ENV <VAR=value>...``
     - Appends to environment variables, with ``:``.
   * - ``APPEND_LIBRARY_DIRS <dir>...``
     - Appends to the library search path.
   * - ``WORKING_DIRECTORY <dir>``
     - Directory the test runs in.
   * - ``SKIP_TEST``
     - Registers the test as skipped.
   * - ``SKIP_RETURN_CODE <code>``
     - Exit code that CTest reports as skipped.

``add_launch_test()`` forwards these arguments to ``ament_add_test()``, and they can be written in any order, also after ``ARGS`` and ``LABELS``.

The test command
----------------

For ``add_launch_test(test/test_greeter.py ARGS "greeter:=...")`` in ``my_package``, the test runs:

.. code-block:: text

   <PYTHON_EXECUTABLE> -m <RUNNER_MODULE> <source dir>/test/test_greeter.py greeter:=...
       --junit-xml=<build dir>/test_results/my_package/test_test_greeter.py.xunit.xml
       --package-name=my_package
       --test-name=test_test_greeter.py

It runs through ``run_test.py`` from ``ament_cmake_test``, which also sets ``PYTHONDONTWRITEBYTECODE=1`` and the ``ENV`` and ``APPEND_ENV`` variables.

Files
-----

For a test with target ``<target>`` in package ``<pkg>``, in the build directory of the package:

.. list-table::
   :header-rows: 1
   :widths: 55 45

   * - File
     - Content
   * - ``test_results/<pkg>/<target>.xunit.xml``
     - JUnit result, read by ``colcon test-result``.
   * - ``launch_test/<target>.txt``
     - Everything the test printed.

If the test does not write a result file, for example because it timed out, the result file has a single ``<target>.xunit.missing_result`` test case with an error.
