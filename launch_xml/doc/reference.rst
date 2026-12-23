Reference
=========

This page lists the tags and substitutions that ``launch`` provides for XML launch files, with their attributes.
Each tag creates the ``launch`` action linked next to it; see the action for what it does.
Tags for ROS, like ``<node>``, come from ``launch_ros``: see the `launch_ros reference <https://docs.ros.org/en/rolling/p/launch_ros/user_docs/reference.html>`_.

In the tables:

- *text* attributes can contain substitutions, which are resolved when the action runs.
- *literal* attributes must be written as a value, without substitutions.
- Attributes are optional unless marked as *required*.

Every action tag also accepts ``if`` or ``unless`` (see :doc:`syntax`).

The root tag
------------

``<launch>`` is the root of every file.
Its only attribute is ``deprecated``: if set, a warning with this text is shown when the file is launched or included.

.. code-block:: text

   [WARNING] [root]: launch file [/path/old.launch.xml] is deprecated: Use new.launch.xml

Launch arguments and configurations
-----------------------------------

``<arg>``: :class:`launch.actions.DeclareLaunchArgument`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``name``
     - literal, required
     - Argument name.
   * - ``default``
     - text
     - Default value.
   * - ``description``
     - literal
     - Shown by ``--show-args``.
   * - ``<choice value=""/>``
     - child tags
     - Allowed values.

``<bool_arg>``: :class:`launch.actions.DeclareBooleanLaunchArgument`, with the same attributes as ``<arg>`` except ``<choice>``.
Only ``true`` and ``false`` (in any case) are accepted.

``<let>``: :class:`launch.actions.SetLaunchConfiguration`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``name``
     - text, required
     - Configuration name.
   * - ``value``
     - text, required
     - Value to set.

``<reset>``: :class:`launch.actions.ResetLaunchConfigurations`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``<keep name="" value=""/>``
     - child tags
     - Configurations to set after clearing.

Processes
---------

``<executable>``: :class:`launch.actions.ExecuteProcess`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``cmd``
     - text, required
     - Command line (see :doc:`syntax`).
   * - ``cwd``
     - text
     - Working directory.
   * - ``name``
     - text
     - Process name for the logs.
   * - ``launch-prefix``
     - text
     - Prefix for the command, e.g. ``gdb -ex run --args``.
   * - ``output``
     - text
     - ``log`` (default), ``screen``, ``both`` or ``own_log``.
   * - ``shell``
     - bool, literal
     - Run the command in a shell.
   * - ``emulate_tty``
     - bool, literal
     - Make the process think it writes to a terminal.
   * - ``on_exit``
     - literal
     - Only ``shutdown``: shut down launch when it exits.
   * - ``respawn``
     - text (bool)
     - Restart the process when it exits.
   * - ``respawn_max_retries``
     - integer, literal
     - Restart at most this many times.
   * - ``respawn_delay``
     - float, literal
     - Seconds to wait before a restart.
   * - ``sigterm_timeout``
     - float, literal
     - Seconds from SIGINT to SIGTERM.
   * - ``sigkill_timeout``
     - float, literal
     - Seconds from SIGTERM to SIGKILL.
   * - ``<env name="" value=""/>``
     - child tags
     - Extra environment variables.

Environment
-----------

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Tag
     - Attributes
     - Action
   * - ``<set_env>``
     - ``name``, ``value``
     - :class:`~launch.actions.SetEnvironmentVariable`
   * - ``<append_env>``
     - ``name``, ``value``, ``prepend``, ``separator``
     - :class:`~launch.actions.AppendEnvironmentVariable`
   * - ``<unset_env>``
     - ``name``
     - :class:`~launch.actions.UnsetEnvironmentVariable`
   * - ``<rep_env>``
     - ``<env name="" value=""/>`` children
     - :class:`~launch.actions.ReplaceEnvironmentVariables`
   * - ``<reset_env>``
     - none
     - :class:`~launch.actions.ResetEnvironment`

All attributes are text.
``name`` and ``value`` are required, and ``prepend`` is a bool (``false`` by default); ``separator`` defaults to ``os.pathsep``, ``:`` on Linux.

.. code-block:: xml

   <launch>
     <set_env name="A" value="1"/>
     <append_env name="A" value="2"/>
     <append_env name="A" value="0" prepend="true" separator=";"/>
     <executable cmd="printenv A" output="screen"/>
   </launch>

.. code-block:: text

   [printenv-1] 0;1:2

Grouping and structure
----------------------

``<group>``: :class:`launch.actions.GroupAction`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``scoped``
     - bool, literal
     - Undo changes to configurations and environment afterwards; ``true`` by default.
   * - ``forwarding``
     - bool, literal
     - Let the group see outside configurations; ``true`` by default.
   * - ``<keep name="" value=""/>``
     - child tags
     - Configurations to set inside the group.
   * - other child tags
     - actions
     - Actions in the group.

``<include>``: :class:`launch.actions.IncludeLaunchDescription`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``file``
     - text, required
     - Launch file to include, in any format.
   * - ``<arg name="" value=""/>``
     - child tags
     - Launch arguments; ``<let>`` also works.

``<timer>``: :class:`launch.actions.TimerAction`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``period``
     - float or text, required
     - Seconds to wait.
   * - ``cancel_on_shutdown``
     - bool or text
     - Cancel the timer if launch shuts down; ``true`` by default.
   * - child tags
     - actions
     - Actions to run.

``<for>``: :class:`launch.actions.ForLoop`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``len``
     - text, required
     - Number of iterations.
   * - ``name``
     - literal, required
     - Name used with ``$(index name)``.
   * - child tags
     - actions
     - Actions repeated in each iteration.

.. code-block:: xml

   <for len="3" name="i">
     <log level="info" message="iteration $(index i)"/>
   </for>

``<for_each>``: :class:`launch.actions.ForEach`

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Attribute
     - Value
     - Description
   * - ``values``
     - text, required
     - YAML mappings separated by ``;``.
   * - child tags
     - actions
     - Actions repeated for each mapping.

Inside the loop, ``$(for-var key)`` is the value of ``key`` in the current mapping; a second argument is the default for mappings without that key.

.. code-block:: xml

   <for_each values="{name: a, n: 1};{name: b}">
     <log level="info" message="$(for-var name) $(for-var n 0)"/>
   </for_each>

.. code-block:: text

   [INFO] [launch.user]: a 1
   [INFO] [launch.user]: b 0

Logging and shutdown
--------------------

.. list-table::
   :header-rows: 1
   :widths: 40 30 30

   * - Tag
     - Attributes
     - Action
   * - ``<log>``
     - ``level`` (required), ``message`` (required)
     - :class:`~launch.actions.Log`
   * - ``<log_debug>``, ``<log_info>``,
       ``<log_warning>``, ``<log_error>``
     - ``message`` (required)
     - :class:`~launch.actions.LogInfo` and similar
   * - ``<shutdown>``
     - ``reason``
     - :class:`~launch.actions.Shutdown`

All attributes are text.
``level`` is a Python logging level, like ``debug``, ``info``, ``warning`` or ``error``, in any case.

Substitutions
-------------

Arguments in square brackets are optional.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Substitution
     - Result
   * - ``$(var name [default])``
     - Value of a launch configuration or argument.
   * - ``$(env NAME [default])``
     - Value of an environment variable.
   * - ``$(eval expression [modules])``
     - Result of a Python expression.
   * - ``$(command 'cmd' [on_stderr])``
     - Output of a command.
   * - ``$(find-exec name)``
     - Full path of an executable in ``PATH``.
   * - ``$(file-content path)``
     - Content of a file.
   * - ``$(dirname)``
     - Directory of the current launch file.
   * - ``$(filename)``
     - Path of the current launch file.
   * - ``$(path-join a b ...)``
     - Arguments joined as a path.
   * - ``$(string-join sep a b ...)``
     - Arguments joined with ``sep``.
   * - ``$(string-strip text)``
     - Text without leading and trailing spaces.
   * - ``$(anon name)``
     - Unique name built from ``name``.
   * - ``$(log_dir)``
     - Log directory of this launch.
   * - ``$(launch_log_dir)``
     - Same as ``$(log_dir)``.
   * - ``$(equals a b)``
     - ``true`` if both are equal.
   * - ``$(not-equals a b)``
     - ``true`` if they are different.
   * - ``$(not value)``
     - Negation of a boolean.
   * - ``$(and a b)``, ``$(or a b)``
     - Boolean and, or.
   * - ``$(all a b ...)``, ``$(any a b ...)``
     - ``true`` if all, or any, are true.
   * - ``$(if cond then [else])``
     - ``then`` if ``cond`` is true, else ``else``.
   * - ``$(index name)``
     - Iteration number in ``<for>``.
   * - ``$(for-var key [default])``
     - Value of ``key`` in ``<for_each>``.

For example:

.. code-block:: xml

   <launch>
     <let name="a" value="true"/>
     <let name="b" value="false"/>
     <log level="info" message="and=$(and $(var a) $(var b))"/>
     <log level="info" message="not=$(not $(var b))"/>
     <log level="info" message="if=$(if $(var a) yes no)"/>
     <log level="info" message="join=$(path-join a b c.txt)"/>
     <log level="info" message="exec=$(find-exec sh)"/>
     <log level="info" message="cmd=$(string-strip $(command 'echo out'))"/>
   </launch>

.. code-block:: text

   [INFO] [launch.user]: and=false
   [INFO] [launch.user]: not=true
   [INFO] [launch.user]: if=yes
   [INFO] [launch.user]: join=a/b/c.txt
   [INFO] [launch.user]: exec=/usr/bin/sh
   [INFO] [launch.user]: cmd=out

``launch_ros`` adds substitutions like ``$(find-pkg-share pkg)`` and ``$(param name)``.
