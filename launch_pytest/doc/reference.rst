Reference
=========

Launch fixtures
---------------

.. code-block:: python

   @launch_pytest.fixture(scope='function', auto_shutdown=True, shutdown_when_idle=True, ...)
   def my_launch_fixture(...):
       return launch.LaunchDescription([...])

:func:`launch_pytest.fixture <launch_pytest.fixture.fixture>` turns a function into a pytest fixture that the plugin runs with a :class:`launch.LaunchService`.
It can be used with or without arguments.

The function must return a :class:`launch.LaunchDescription`, or a sequence whose first item is a :class:`launch.LaunchDescription`.
Tests that ask for the fixture by name receive that return value.

.. list-table::
   :header-rows: 1

   * - Argument
     - Default
     - Description
   * - ``auto_shutdown``
     - ``True``
     - Shut launch down after the active tests.
   * - ``shutdown_when_idle``
     - ``True``
     - End launch when it has nothing left to do.
   * - Other arguments
     -
     - Passed to ``pytest.fixture()``, like ``scope`` and ``params``.

With ``auto_shutdown=False``, launch must end by itself, for example because all its processes exit.

The ``launch`` mark
-------------------

.. code-block:: python

   @pytest.mark.launch(fixture=my_launch_fixture, shutdown=False)
   def test_something():
       ...

.. list-table::
   :header-rows: 1

   * - Argument
     - Description
   * - ``fixture``
     - The launch fixture function. Required.
   * - ``shutdown``
     - ``True`` to run the test after launch is shut down.

A test marked without ``fixture`` is skipped with a warning:

.. code-block:: text

   SKIPPED [1] test_no_fixture.py:4: "fixture" keyword argument is required in a pytest.mark.launch() decorator

When each kind of test runs:

.. list-table::
   :header-rows: 1

   * - Kind
     - While launch runs
     - After shutdown
   * - Function
     - Yes, in a worker thread
     - With ``shutdown=True``
   * - Coroutine
     - Yes, in the event loop
     - With ``shutdown=True``
   * - Generator
     - Until ``yield``
     - After ``yield``
   * - Async generator
     - Until ``yield``
     - After ``yield``

A generator must not yield more than once.
Generators can't be marked with ``shutdown=True``.

Fixtures provided by the plugin
-------------------------------

.. list-table::
   :header-rows: 1

   * - Fixture
     - Description
   * - ``launch_service``
     - The :class:`launch.LaunchService` that runs the launch description.
   * - ``launch_context``
     - The :class:`launch.LaunchContext` of that service.
   * - ``event_loop``
     - The asyncio event loop of launch and of the async tests.

When a module has a launch fixture with ``module`` or ``class`` scope, these three fixtures get that scope in that module.

Actions
-------

:class:`launch_pytest.actions.ReadyToTest <launch_testing.actions.ReadyToTest>` starts the tests when it executes.
It is the same class as :class:`launch_testing.actions.ReadyToTest`.
A launch description must contain at most one; if it has none, one is added at the end.

Process helpers
---------------

All the helpers are in :mod:`launch_pytest.tools.process`, and also in :mod:`launch_pytest.tools`.
Their first two arguments are the launch context and the :class:`launch.actions.ExecuteProcess` action, and all accept a ``timeout`` in seconds.
Without a ``timeout`` they wait as long as it takes.

.. list-table::
   :header-rows: 1

   * - Async
     - Sync
     - Waits until
   * - ``wait_for_start``
     - ``wait_for_start_sync``
     - The process starts.
   * - ``wait_for_exit``
     - ``wait_for_exit_sync``
     - The process exits.
   * - ``wait_for_output``
     - ``wait_for_output_sync``
     - The function returns ``True`` for stdout.
   * - ``wait_for_stderr``
     - ``wait_for_stderr_sync``
     - The function returns ``True`` for stderr.
   * - ``assert_output``
     - ``assert_output_sync``
     - The function doesn't fail for stdout.
   * - ``assert_stderr``
     - ``assert_stderr_sync``
     - The function doesn't fail for stderr.

The ``wait_*`` helpers return ``True`` on success and ``False`` on timeout.
``wait_for_start`` and ``wait_for_exit`` return ``True`` right away if the process has already started or exited.
For the ``assert_*`` helpers, the function fails when it raises ``AssertionError`` or returns ``False``.
They return nothing on success, and raise an ``AssertionError`` on timeout.
The output helpers need ``cached_output=True`` on the process.
