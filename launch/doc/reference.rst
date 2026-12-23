Reference
=========

This page lists the actions and substitutions provided by ``launch``, with the names used for them in XML and YAML launch files.
Follow the links for the arguments of each one.
In XML and YAML the arguments are attributes, whose names can differ from the Python ones, e.g. ``<arg>`` uses ``default`` instead of ``default_value`` and ``<log>`` uses ``message`` instead of ``msg``; many classes show an XML example.

Packages like ``launch_ros`` add more actions and substitutions, e.g. ``launch_ros.actions.Node`` (``<node>``).

Actions
-------

Every action accepts a ``condition`` argument, which is the ``if`` or ``unless`` attribute in XML and YAML.
Actions without a tag can only be used from Python.

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Python
     - XML / YAML
     - Description
   * - :class:`~launch.actions.AppendEnvironmentVariable`
     - ``append_env``
     - Append to an environment variable, or set it if it is not set.
   * - :class:`~launch.actions.DeclareBooleanLaunchArgument`
     - ``bool_arg``
     - Declare a launch argument that only accepts ``true`` or ``false``.
   * - :class:`~launch.actions.DeclareLaunchArgument`
     - ``arg``
     - Declare a launch argument, with optional default value, description and choices.
   * - :class:`~launch.actions.EmitEvent`
     -
     - Emit an event.
   * - :class:`~launch.actions.ExecuteLocal`
     -
     - Base class of actions that run a local process; use ``ExecuteProcess`` instead.
   * - :class:`~launch.actions.ExecuteProcess`
     - ``executable``
     - Run a process.
   * - :class:`~launch.actions.ForEach`
     - ``for_each``
     - Repeat actions for each item of a list.
   * - :class:`~launch.actions.ForLoop`
     - ``for``
     - Repeat actions a given number of times.
   * - :class:`~launch.actions.GroupAction`
     - ``group``
     - Group actions, to apply a condition to all of them or to scope launch configurations and environment.
   * - :class:`~launch.actions.IncludeLaunchDescription`
     - ``include``
     - Include another launch file.
   * - :class:`~launch.actions.Log`
     - ``log``
     - Log a message with the given level.
   * - :class:`~launch.actions.LogDebug`
     - ``log_debug``
     - Log a message with level DEBUG.
   * - :class:`~launch.actions.LogError`
     - ``log_error``
     - Log a message with level ERROR.
   * - :class:`~launch.actions.LogInfo`
     - ``log_info``
     - Log a message with level INFO.
   * - :class:`~launch.actions.LogWarning`
     - ``log_warning``
     - Log a message with level WARNING.
   * - :class:`~launch.actions.OpaqueCoroutine`
     -
     - Run a Python coroutine in the launch event loop.
   * - :class:`~launch.actions.OpaqueFunction`
     -
     - Call a Python function, and run the actions it returns.
   * - :class:`~launch.actions.PopEnvironment`
     -
     - Restore the environment saved by ``PushEnvironment``.
   * - :class:`~launch.actions.PopLaunchConfigurations`
     -
     - Restore the launch configurations saved by ``PushLaunchConfigurations``.
   * - :class:`~launch.actions.PushEnvironment`
     -
     - Save the environment.
   * - :class:`~launch.actions.PushLaunchConfigurations`
     -
     - Save the launch configurations.
   * - :class:`~launch.actions.RegisterEventHandler`
     -
     - Register an event handler.
   * - :class:`~launch.actions.ReplaceEnvironmentVariables`
     - ``rep_env``
     - Replace all environment variables.
   * - :class:`~launch.actions.ResetEnvironment`
     - ``reset_env``
     - Undo all changes made to the environment.
   * - :class:`~launch.actions.ResetLaunchConfigurations`
     - ``reset``
     - Clear the launch configurations, optionally setting some afterwards.
   * - :class:`~launch.actions.SetEnvironmentVariable`
     - ``set_env``
     - Set an environment variable.
   * - :class:`~launch.actions.SetLaunchConfiguration`
     - ``let``
     - Set a launch configuration.
   * - :class:`~launch.actions.Shutdown`
     - ``shutdown``
     - Shut down the launch.
   * - :class:`~launch.actions.TimerAction`
     - ``timer``
     - Run actions after a delay.
   * - :class:`~launch.actions.UnregisterEventHandler`
     -
     - Unregister an event handler.
   * - :class:`~launch.actions.UnsetEnvironmentVariable`
     - ``unset_env``
     - Unset an environment variable.
   * - :class:`~launch.actions.UnsetLaunchConfiguration`
     -
     - Unset a launch configuration.

Substitutions
-------------

In XML and YAML, substitutions are written as ``$(name arguments...)`` inside any attribute value, and can be nested.
Arguments are separated by spaces; quote an argument that contains spaces with single quotes, e.g. ``$(eval '2 + 3')``.
Arguments in square brackets below are optional.

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - Python
     - XML / YAML
     - Value
   * - :class:`~launch.substitutions.AllSubstitution`
     - ``$(all value...)``
     - ``true`` if all the values are true.
   * - :class:`~launch.substitutions.AndSubstitution`
     - ``$(and left right)``
     - ``true`` if both values are true.
   * - :class:`~launch.substitutions.AnonName`
     - ``$(anon name)``
     - A unique name based on ``name``; the same ``name`` gives the same result within a launch.
   * - :class:`~launch.substitutions.AnySubstitution`
     - ``$(any value...)``
     - ``true`` if any of the values is true.
   * - :class:`~launch.substitutions.Command`
     - ``$(command cmd [on_stderr])``
     - The output of a command. ``on_stderr`` is ``fail`` (default), ``ignore``, ``warn`` or ``capture``.
   * - :class:`~launch.substitutions.EnvironmentVariable`
     - ``$(env name [default])``
     - The value of an environment variable.
   * - :class:`~launch.substitutions.EqualsSubstitution`
     - ``$(equals left right)``
     - ``true`` if both values are equal.
   * - :class:`~launch.substitutions.FileContent`
     - ``$(file-content path)``
     - The contents of a file.
   * - :class:`~launch.substitutions.FindExecutable`
     - ``$(find-exec name)``
     - The full path of an executable on the ``PATH``.
   * - :class:`~launch.substitutions.ForEachVar`
     - ``$(for-var name [default])``
     - A value of the current ``ForEach`` item.
   * - :class:`~launch.substitutions.ForLoopIndex`
     - ``$(index name)``
     - The index of the current ``ForLoop`` iteration.
   * - :class:`~launch.substitutions.IfElseSubstitution`
     - ``$(if condition if_value [else_value])``
     - One of two values, depending on a condition.
   * - :class:`~launch.substitutions.LaunchConfiguration`
     - ``$(var name [default])``
     - The value of a launch configuration, e.g. a launch argument.
   * - :class:`~launch.substitutions.LaunchLogDir`
     - ``$(log_dir), $(launch_log_dir)``
     - The log directory of the current launch.
   * - :class:`~launch.substitutions.LocalSubstitution`
     -
     - A local of the launch context, e.g. ``event`` in an event handler.
   * - :class:`~launch.substitutions.NotEqualsSubstitution`
     - ``$(not-equals left right)``
     - ``true`` if the values are different.
   * - :class:`~launch.substitutions.NotSubstitution`
     - ``$(not value)``
     - The negation of a boolean value.
   * - :class:`~launch.substitutions.OrSubstitution`
     - ``$(or left right)``
     - ``true`` if either value is true.
   * - :class:`~launch.substitutions.PathJoinSubstitution`
     - ``$(path-join part...)``
     - Path parts joined with the platform's separator.
   * - :class:`~launch.substitutions.PathSubstitution`
     -
     - A ``pathlib.Path`` like wrapper of ``PathJoinSubstitution``, supporting the ``/`` operator.
   * - :class:`~launch.substitutions.PythonExpression`
     - ``$(eval expression [modules])``
     - The result of a Python expression. ``modules`` is a comma-separated list of modules to import.
   * - :class:`~launch.substitutions.StringJoinSubstitution`
     - ``$(string-join delimiter value...)``
     - Values joined with a delimiter.
   * - :class:`~launch.substitutions.StringStripSubstitution`
     - ``$(string-strip value)``
     - A value without leading and trailing whitespace.
   * - :class:`~launch.substitutions.TextSubstitution`
     -
     - A literal string; plain strings are converted to it automatically.
   * - :class:`~launch.substitutions.ThisLaunchFile`
     - ``$(filename)``
     - The absolute path of the current launch file.
   * - :class:`~launch.substitutions.ThisLaunchFileDir`
     - ``$(dirname)``
     - The absolute path of the directory of the current launch file.

Conditions and event handlers
-----------------------------

- :class:`launch.conditions.IfCondition` and :class:`launch.conditions.UnlessCondition` are the ``if`` and ``unless`` attributes.
- The event handlers in :mod:`launch.event_handlers` react to the events in :mod:`launch.events`; they can only be used from Python, see :doc:`tutorials`.
