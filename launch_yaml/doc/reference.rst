Reference
=========

This page lists the entities that ``launch`` provides, with the keys each one accepts in YAML and the type of their values.
What each action does is explained in the `launch documentation <https://docs.ros.org/en/rolling/p/launch/>`__; the ROS specific entities, such as ``node``, are in the `launch_ros documentation <https://docs.ros.org/en/rolling/p/launch_ros/>`__.

Types are written as follows:

- *string*: a YAML string. It can contain substitutions. Numbers and booleans must be quoted, e.g. ``"3"`` or ``"true"``.
- *bool*, *number*, *integer*: a YAML value of that type, without quotes.
- *list of name/value*: a list of mappings with ``name`` and ``value`` strings, e.g. ``[{name: A, value: "1"}]``.
- *children*: a list of entities, under ``children`` or as the value of the entity (see :doc:`writing`).

Every entity also accepts ``if`` and ``unless``, strings that make it run only when they evaluate to true or false, e.g. ``if: $(var use_gui)``.

Root
----

``launch``
   The root of the file.
   Its value is the list of entities, or a mapping with:

   - ``children`` (children): the entities.
   - ``deprecated`` (string, optional): prints a warning with this text when the file is used.

Arguments and configurations
----------------------------

``arg``
   Declares a launch argument (:class:`launch.actions.DeclareLaunchArgument`).

   - ``name`` (string): name of the argument.
   - ``default`` (string, optional): default value. Without it, the argument must be given.
   - ``description`` (string, optional): shown by ``ros2 launch --show-args``.
   - ``choice`` (list, optional): allowed values, as a list of mappings with ``value``, e.g. ``[{value: red}, {value: green}]``.

``bool_arg``
   Declares an argument that must be ``true`` or ``false``, in lowercase, capitalized or uppercase (:class:`launch.actions.DeclareBooleanLaunchArgument`).
   Same keys as ``arg``, except ``choice``. The ``default`` is a string, e.g. ``default: "false"``.

``let``
   Sets a launch configuration (:class:`launch.actions.SetLaunchConfiguration`).

   - ``name`` (string): name of the configuration.
   - ``value`` (string): value, read with ``$(var name)``.

``reset``
   Clears all launch configurations (:class:`launch.actions.ResetLaunchConfigurations`).

   - ``keep`` (list of name/value, optional): configurations to set after clearing.

Processes
---------

``executable``
   Runs a process (:class:`launch.actions.ExecuteProcess`).

   - ``cmd`` (string): command line. It is split into arguments like a shell would, but no shell is used unless ``shell`` is true.
   - ``name`` (string, optional): name used in the logs. Defaults to the executable name.
   - ``cwd`` (string, optional): working directory.
   - ``env`` (list of name/value, optional): environment variables added for this process.
   - ``output`` (string, optional): ``log`` (default), ``screen``, ``both``, ``own_log`` or ``full``.
   - ``launch-prefix`` (string, optional): prepended to the command, e.g. ``gdb -ex run --args``.
   - ``shell`` (bool, optional): run the command in a shell.
   - ``emulate_tty`` (bool, optional): give the process a pseudo-terminal.
   - ``respawn`` (string, optional): ``"true"`` to restart the process when it exits.
   - ``respawn_max_retries`` (integer, optional): how many times to restart it; ``-1`` (default) is no limit.
   - ``respawn_delay`` (number, optional): seconds to wait before restarting it.
   - ``sigterm_timeout`` (number, optional): seconds to wait after SIGINT before sending SIGTERM.
   - ``sigkill_timeout`` (number, optional): seconds to wait after SIGTERM before sending SIGKILL.
   - ``on_exit`` (string, optional): only ``shutdown``, which shuts down launch when the process exits.

Environment variables
---------------------

``set_env``
   Sets an environment variable for the processes started after it (:class:`launch.actions.SetEnvironmentVariable`).

   - ``name`` (string): name of the variable.
   - ``value`` (string): value.

``append_env``
   Appends a value to an environment variable (:class:`launch.actions.AppendEnvironmentVariable`).

   - ``name`` (string): name of the variable.
   - ``value`` (string): value to add.
   - ``prepend`` (bool, or a string with a substitution, optional): add it at the start instead.
   - ``separator`` (string, optional): separator between values, ``os.pathsep`` by default.

``unset_env``
   Removes an environment variable (:class:`launch.actions.UnsetEnvironmentVariable`).

   - ``name`` (string): name of the variable.

``rep_env``
   Replaces the whole environment (:class:`launch.actions.ReplaceEnvironmentVariables`).

   - ``env`` (list of name/value, optional): the new environment.

``reset_env``
   Restores the environment that launch started with (:class:`launch.actions.ResetEnvironment`).
   It has no keys: write it as ``reset_env: {}``, or as ``reset_env:`` with no value.

Grouping, including and repeating
---------------------------------

``group``
   Groups entities (:class:`launch.actions.GroupAction`).

   - ``children`` (children): the entities of the group.
   - ``scoped`` (bool, optional): keep launch configurations and environment changes inside the group. True by default.
   - ``forwarding`` (bool, optional): when false, a scoped group starts without the launch configurations and environment variables from outside. True by default.
   - ``keep`` (list of name/value, optional): configurations to set in the group. They are evaluated before ``forwarding`` clears the others.

``include``
   Includes another launch file, in any format (:class:`launch.actions.IncludeLaunchDescription`).

   - ``file`` (string): path of the launch file, e.g. ``$(dirname)/other.launch.yaml``.
   - ``arg`` (list of name/value, optional): arguments for the included file.
   - ``let`` (list of name/value, optional): same as ``arg``.

``for``
   Repeats its children a number of times (:class:`launch.actions.ForLoop`).

   - ``len`` (string): number of iterations, e.g. ``"3"`` or ``$(var count)``.
   - ``name`` (string): name of the index, read with ``$(for-var name)``. It cannot contain substitutions.
   - ``children`` (children): the entities to repeat.

``for_each``
   Repeats its children once per set of values (:class:`launch.actions.ForEach`).

   - ``values`` (string): sets of values separated by ``;``, each a YAML mapping, e.g. ``"{name: a, id: 1};{name: b, id: 2}"``. Each key is read with ``$(for-var key)``.
   - ``children`` (children): the entities to repeat.

``timer``
   Runs its children after a delay (:class:`launch.actions.TimerAction`).

   - ``period`` (number, or a string with a substitution): delay in seconds.
   - ``cancel_on_shutdown`` (bool, or a string with a substitution, optional): cancel the timer when launch shuts down. True by default.
   - ``children`` (children): the entities to run.

Logging and shutdown
--------------------

``log``
   Logs a message (:class:`launch.actions.Log`).

   - ``message`` (string): the message.
   - ``level`` (string): ``debug``, ``info``, ``warning``, ``error`` or ``critical``, in any case.

``log_debug``, ``log_info``, ``log_warning``, ``log_error``
   Log a message at that level (:class:`launch.actions.LogDebug`, :class:`launch.actions.LogInfo`, :class:`launch.actions.LogWarning`, :class:`launch.actions.LogError`).

   - ``message`` (string): the message.

``shutdown``
   Shuts down launch (:class:`launch.actions.Shutdown`).

   - ``reason`` (string, optional): reason stored in the shutdown event, for event handlers written in Python.

Example
-------

This file uses every entity above, and runs as shown:

.. code-block:: yaml

   launch:
   - arg:
       name: robot
       default: r1
       description: Name of the robot
   - arg:
       name: color
       default: red
       choice:
       - value: red
       - value: green
   - bool_arg:
       name: verbose
       default: "false"
   - let:
       name: mode
       value: fast
   - log:
       level: warning
       message: "robot=$(var robot) color=$(var color) verbose=$(var verbose)"
   - log_debug:
       message: not shown at the default level
   - log_info:
       if: $(var verbose)
       message: only when verbose
   - log_info:
       unless: $(var verbose)
       message: only when not verbose
   - set_env:
       name: GREETING
       value: hello
   - append_env:
       name: MY_PATH
       value: /opt/a
   - append_env:
       name: MY_PATH
       value: /opt/b
       prepend: true
       separator: ":"
   - executable:
       cmd: bash -c "echo $GREETING $MY_PATH $LOCAL"
       name: show_env
       output: screen
       env:
       - name: LOCAL
         value: only_here
   - unset_env:
       name: GREETING
   - group:
       scoped: true
       forwarding: false
       keep:
       - name: robot
         value: $(var robot)
       children:
       - log_info:
           message: "in group: robot=$(var robot) mode=$(var mode unset)"
   - include:
       file: $(dirname)/included.launch.yaml
       arg:
       - name: robot
         value: r2
       let:
       - name: mode
         value: slow
   - for:
       len: "2"
       name: i
       children:
       - log_info:
           message: "for index $(for-var i)"
   - for_each:
       values: "{name: a, id: 1};{name: b, id: 2}"
       children:
       - log_info:
           message: "for_each $(for-var name) $(for-var id)"
   - timer:
       period: 1.0
       cancel_on_shutdown: true
       children:
       - shutdown:
           reason: done

where ``included.launch.yaml`` is:

.. code-block:: yaml

   launch:
   - arg:
       name: robot
   - log_info:
       message: "included for $(var robot) (mode $(var mode))"

.. code-block:: console

   $ ros2 launch actions.launch.yaml
   ...
   [WARNING] [launch.user]: robot=r1 color=red verbose=false
   [INFO] [launch.user]: only when not verbose
   [INFO] [launch.user]: in group: robot=r1 mode=unset
   [INFO] [launch.user]: included for r2 (mode slow)
   [INFO] [launch.user]: for index 0
   [INFO] [launch.user]: for index 1
   [INFO] [launch.user]: for_each a 1
   [INFO] [launch.user]: for_each b 2
   [INFO] [show_env-1]: process started with pid [12345]
   [show_env-1] hello /opt/b:/opt/a only_here
   [INFO] [show_env-1]: process has finished cleanly [pid 12345]

The keys of ``executable`` not used there, and the environment entities, are shown in:

.. code-block:: yaml

   launch:
   - set_env:
       name: KEEP_ME
       value: kept
   - set_env:
       name: DROP_ME
       value: dropped
   - group:
       children:
       - rep_env:
           env:
           - name: ONLY_VAR
             value: alone
       - executable:
           cmd: bash -c "echo after rep_env, ONLY_VAR=$ONLY_VAR KEEP_ME=$KEEP_ME"
           output: screen
           name: after_rep_env
       - reset_env: {}
       - executable:
           cmd: bash -c "echo after reset_env, KEEP_ME=$KEEP_ME"
           output: screen
           name: after_reset_env
   - let:
       name: a
       value: "1"
   - let:
       name: b
       value: "2"
   - reset:
       keep:
       - name: a
         value: $(var a)
   - log_info:
       message: "after reset: a=$(var a) b=$(var b unset)"
   - executable:
       cmd: pwd
       cwd: /tmp
       output: screen
       name: in_tmp
   - executable:
       cmd: echo $0
       shell: true
       output: screen
       name: with_shell
   - executable:
       cmd: echo prefixed
       launch-prefix: time -p
       output: screen
       name: with_prefix
   - executable:
       cmd: bash -c "echo try; exit 1"
       output: screen
       name: retry
       respawn: "true"
       respawn_max_retries: 1
       respawn_delay: 0.5
   - executable:
       cmd: sleep 100
       name: sleeper
       emulate_tty: true
       sigterm_timeout: 2.0
       sigkill_timeout: 1
   - timer:
       period: 3
       children:
       - executable:
           cmd: "true"
           name: stopper
           on_exit: shutdown

Substitutions
-------------

Substitutions are the same in XML and YAML, and are listed in the `launch reference <https://docs.ros.org/en/rolling/p/launch/user_docs/reference.html>`__.

Python API
----------

``launch_yaml`` provides three classes, documented in the API reference of this package:

- ``launch_yaml.Parser`` loads a YAML file into an entity tree, and is registered with ``launch`` under the ``launch.frontend.parser`` entry point.
- ``launch_yaml.Entity`` wraps one entity of the file.
- ``launch_yaml.launch_description_sources.YAMLLaunchDescriptionSource`` loads a YAML launch file from Python, see :doc:`getting_started`.

Actions that support XML and YAML read their keys from an entity in their ``parse`` class method, using the same calls for both formats.
For this YAML:

.. code-block:: yaml

   tag:
     value1: '2'
     value2: 2
     value3: 2.0
     env:
     - name: a
       value: '100'
     - name: b
       value: stuff
     children:
     - executable:
         cmd: ls

``get_attr`` returns the value of a key and checks its type:

.. code-block:: python

   entity.get_attr('value1')                   # '2'
   entity.get_attr('value2', data_type=int)    # 2
   entity.get_attr('value3', data_type=float)  # 2.0
   entity.get_attr('value2', data_type=float)  # 2.0: an integer is accepted as a float
   entity.get_attr('value3')                   # TypeError: a float is not a string
   entity.get_attr('missing', optional=True)   # None

- ``data_type`` is ``str`` by default, and can be ``int``, ``float``, ``bool``, a uniform list such as ``List[int]``, ``List[Entity]`` for a list of entities, or ``None`` for any of the scalar types or a uniform list of them.
- ``can_be_str`` is ``True`` by default, so a string is also accepted for any ``data_type``: ``entity.get_attr('value1', data_type=int)`` returns ``'2'``.
  This lets the value be a substitution; pass it to ``parser.parse_if_substitutions()`` to get either the typed value or a list of substitutions.
  Pass ``can_be_str=False`` to accept only ``data_type``.
- A missing key raises ``AttributeError`` unless ``optional=True``.

A list of name/value entities is read with ``data_type=List[Entity]``, and the children with ``children``:

.. code-block:: python

   env = entity.get_attr('env', data_type=List[Entity])
   [(e.get_attr('name'), e.get_attr('value')) for e in env]  # [('a', '100'), ('b', 'stuff')]
   [child.type_name for child in entity.children]            # ['executable']

After parsing, ``entity.assert_entity_completely_parsed()`` raises ``ValueError`` if a key was not read; this is what reports typos in launch files.
