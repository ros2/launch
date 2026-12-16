Tutorials
=========

Each section is a small, self-contained launch file that shows one feature.
The examples use ``echo``, ``sleep`` and ``sh`` so they run anywhere, without ROS nodes.
Save each file and run it with ``ros2 launch <file>``, as described in :doc:`getting_started`.
The log lines that every run prints at the start (log directory and verbosity) are left out of the outputs below.

.. contents:: Sections
   :local:
   :depth: 1

Arguments and substitutions
---------------------------

Arguments make a launch file configurable from the command line or from a launch file that includes it.
Substitutions compute values when the launch file runs: the value of an argument, an environment variable, a Python expression, a path, or the output of a command.

Save this as ``args.launch.py``, next to a ``config/params.yaml`` file containing ``rate: 10``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import DeclareLaunchArgument, LogInfo
   from launch.substitutions import (
       Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution,
       PythonExpression, StringStripSubstitution, ThisLaunchFileDir)
   
   
   def generate_launch_description():
       mode = LaunchConfiguration('mode')
       rate = LaunchConfiguration('rate')
       config = PathJoinSubstitution([ThisLaunchFileDir(), 'config', 'params.yaml'])
       return LaunchDescription([
           DeclareLaunchArgument('mode', default_value='fast', choices=['fast', 'slow']),
           DeclareLaunchArgument('rate', default_value='10'),
           LogInfo(msg=['mode: ', mode]),
           LogInfo(msg=['period: ', PythonExpression(['1.0 / ', rate])]),
           LogInfo(msg=['robot: ', EnvironmentVariable('ROBOT_NAME', default_value='unnamed')]),
           LogInfo(msg=['config: ', config]),
           LogInfo(msg=['file says: ', StringStripSubstitution(Command(['cat ', config]))]),
       ])

.. code-block:: console

   $ ROBOT_NAME=r2 ros2 launch args.launch.py rate:=4
   [INFO] [launch.user]: mode: fast
   [INFO] [launch.user]: period: 0.25
   [INFO] [launch.user]: robot: r2
   [INFO] [launch.user]: config: /path/to/config/params.yaml
   [INFO] [launch.user]: file says: rate: 10

``choices`` restricts the values an argument accepts:

.. code-block:: console

   $ ros2 launch args.launch.py mode:=medium
   [ERROR] [launch.actions.declare_launch_argument]: Argument "mode" provided value "medium" is not valid. Valid options are: ['fast', 'slow']
   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Argument "mode" provided value "medium" is not valid. Valid options are: ['fast', 'slow']

The same file in XML, with identical output:

.. code-block:: xml

   <launch>
     <arg name="mode" default="fast">
       <choice value="fast"/>
       <choice value="slow"/>
     </arg>
     <arg name="rate" default="10"/>
     <log_info message="mode: $(var mode)"/>
     <log_info message="period: $(eval '1.0 / $(var rate)')"/>
     <log_info message="robot: $(env ROBOT_NAME unnamed)"/>
     <log_info message="config: $(path-join $(dirname) config params.yaml)"/>
     <log_info message="file says: $(string-strip $(command 'cat $(path-join $(dirname) config params.yaml)'))"/>
   </launch>

A few things to keep in mind:

- An argument without a default value is required; launching without it fails.
- :class:`launch.substitutions.ThisLaunchFileDir` (``$(dirname)``) is the directory of the launch file, which makes paths independent of the current directory.
- :class:`launch.substitutions.Command` returns everything the command prints, including the trailing newline, so it is usually wrapped in :class:`launch.substitutions.StringStripSubstitution` (``$(string-strip ...)``).
- :class:`launch.substitutions.PythonExpression` evaluates arbitrary Python; only use it with trusted input.

Conditions
----------

Every action accepts a ``condition``.
:class:`launch.conditions.IfCondition` runs the action when its expression is true, and :class:`launch.conditions.UnlessCondition` when it is false.
To apply a condition to several actions at once, put them in a :class:`launch.actions.GroupAction`:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo
   from launch.conditions import IfCondition, UnlessCondition
   from launch.substitutions import EqualsSubstitution, LaunchConfiguration
   
   
   def generate_launch_description():
       use_sim = LaunchConfiguration('use_sim')
       robot = LaunchConfiguration('robot')
       return LaunchDescription([
           DeclareLaunchArgument('use_sim', default_value='false'),
           DeclareLaunchArgument('robot', default_value='small'),
           LogInfo(msg='starting the simulator', condition=IfCondition(use_sim)),
           LogInfo(msg='connecting to the hardware', condition=UnlessCondition(use_sim)),
           GroupAction(
               condition=IfCondition(EqualsSubstitution(robot, 'big')),
               actions=[
                   LogInfo(msg='big robot: loading the arm'),
                   LogInfo(msg='big robot: loading the gripper'),
               ]),
       ])

.. code-block:: console

   $ ros2 launch cond.launch.py
   [INFO] [launch.user]: connecting to the hardware

   $ ros2 launch cond.launch.py use_sim:=true robot:=big
   [INFO] [launch.user]: starting the simulator
   [INFO] [launch.user]: big robot: loading the arm
   [INFO] [launch.user]: big robot: loading the gripper

In XML the condition is the ``if`` or ``unless`` attribute:

.. code-block:: xml

   <launch>
     <arg name="use_sim" default="false"/>
     <arg name="robot" default="small"/>
     <log_info message="starting the simulator" if="$(var use_sim)"/>
     <log_info message="connecting to the hardware" unless="$(var use_sim)"/>
     <group if="$(equals $(var robot) big)">
       <log_info message="big robot: loading the arm"/>
       <log_info message="big robot: loading the gripper"/>
     </group>
   </launch>

The expression must evaluate to ``true``, ``false``, ``1`` or ``0`` (case insensitive); anything else is an error.
:class:`launch.substitutions.EqualsSubstitution`, :class:`launch.substitutions.NotEqualsSubstitution`, :class:`launch.substitutions.AndSubstitution`, :class:`launch.substitutions.OrSubstitution` and :class:`launch.substitutions.NotSubstitution` build such expressions without ``PythonExpression``.

Including other launch files
----------------------------

:class:`launch.actions.IncludeLaunchDescription` runs another launch file as if its contents had been copied into the current one, setting its arguments with ``launch_arguments``.
This example includes ``hello.launch.py`` from :doc:`getting_started` twice:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo
   from launch.launch_description_sources import AnyLaunchDescriptionSource
   from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, ThisLaunchFileDir
   
   
   def generate_launch_description():
       hello = PathJoinSubstitution([ThisLaunchFileDir(), 'hello.launch.py'])
       return LaunchDescription([
           IncludeLaunchDescription(
               AnyLaunchDescriptionSource(hello),
               launch_arguments={'message': 'first'}.items()),
           LogInfo(msg=['after the first include, message is: ',
                        LaunchConfiguration('message', default='<unset>')]),
           GroupAction([
               IncludeLaunchDescription(
                   AnyLaunchDescriptionSource(hello),
                   launch_arguments={'message': 'second'}.items()),
           ]),
           LogInfo(msg=['after the group, message is: ',
                        LaunchConfiguration('message', default='<unset>')]),
       ])

.. code-block:: console

   $ ros2 launch parent.launch.py
   [INFO] [launch.user]: Starting echo with: first
   [INFO] [launch.user]: after the first include, message is: first
   [INFO] [launch.user]: Starting echo with: second
   [INFO] [launch.user]: after the group, message is: first
   ...
   [echo-1] first
   [echo-2] second

The first include shows that launch configurations are not scoped by an include: ``message`` is still set afterwards, and would be seen by every later action, including other includes.
Wrapping the include in a :class:`launch.actions.GroupAction`, which is scoped by default, discards those changes when the group ends:

.. figure:: images/scoping.png
   :alt: Changes made by an include leak into the parent, unless the include is inside a scoped group

   Launch configurations after an include, with and without a scoped group.

The XML version uses ``<include>`` and ``<group>``, and here includes the XML version of ``hello`` the second time:

.. code-block:: xml

   <launch>
     <include file="$(dirname)/hello.launch.py">
       <arg name="message" value="first"/>
     </include>
     <log_info message="after the first include, message is: $(var message '&lt;unset&gt;')"/>
     <group>
       <include file="$(dirname)/hello.launch.xml">
         <arg name="message" value="second"/>
       </include>
     </group>
     <log_info message="after the group, message is: $(var message '&lt;unset&gt;')"/>
   </launch>

Process output
--------------

The ``output`` argument of :class:`launch.actions.ExecuteProcess` decides where the output of a process goes.
``talk.sh`` prints one line to each stream:

.. code-block:: sh

   #!/bin/sh
   echo "to stdout"
   echo "to stderr" >&2

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import ExecuteProcess
   from launch.substitutions import PathJoinSubstitution, ThisLaunchFileDir
   
   
   def generate_launch_description():
       talk = PathJoinSubstitution([ThisLaunchFileDir(), 'talk.sh'])
       return LaunchDescription([
           ExecuteProcess(cmd=[talk], name='default_log', output='log'),
           ExecuteProcess(cmd=[talk], name='screen', output='screen'),
           ExecuteProcess(cmd=[talk], name='both', output='both'),
           ExecuteProcess(cmd=[talk], name='custom', output='screen',
                          output_format='custom says: {line}'),
       ])

.. code-block:: console

   $ ros2 launch output.launch.py
   [screen-2] to stdout
   [both-3] to stdout
   custom says: to stdout
   [default_log-1] to stderr
   [screen-2] to stderr
   [both-3] to stderr
   custom says: to stderr

The default, ``'log'``, writes both streams to ``launch.log`` in the log directory, and also prints stderr, so errors are never hidden:

.. figure:: images/output.png
   :alt: Table of where stdout and stderr go for each value of the output argument

   Destinations of stdout and stderr for each value of ``output``.

The log directory is printed at the start of each run, and defaults to a new directory under ``~/.ros/log``.
``output_format`` changes the prefix of each line printed on the screen; ``{line}`` is the line itself and ``{this}`` is the action.

Programs often buffer their output, or disable colors, when it does not go to a terminal.
``emulate_tty=True`` runs the process in a pseudo terminal to avoid that.
The ``emulate_tty`` launch configuration, e.g. set with :class:`launch.actions.SetLaunchConfiguration`, overrides this argument for every process.

Reacting to events
------------------

Everything that happens during a launch is an event: a process starting, writing output or exiting, a timer firing, or the launch shutting down.
:class:`launch.actions.RegisterEventHandler` registers a handler that returns more actions when a matching event happens:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import (
       EmitEvent, ExecuteProcess, LogInfo, RegisterEventHandler, TimerAction)
   from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart, OnShutdown
   from launch.events import Shutdown
   from launch.substitutions import LocalSubstitution
   
   
   def generate_launch_description():
       setup = ExecuteProcess(cmd=['sleep', '1'], name='setup')
       worker = ExecuteProcess(
           cmd=['sh', '-c', 'for i in 1 2 3; do echo tick $i; sleep 0.5; done; echo done'],
           name='worker', output='screen')
   
       return LaunchDescription([
           setup,
           RegisterEventHandler(OnProcessStart(
               target_action=setup,
               on_start=[LogInfo(msg='setup started')])),
           RegisterEventHandler(OnProcessExit(
               target_action=setup,
               on_exit=[LogInfo(msg='setup finished, starting worker'), worker])),
           RegisterEventHandler(OnProcessIO(
               target_action=worker,
               on_stdout=lambda event: (
                   EmitEvent(event=Shutdown(reason='worker is done'))
                   if b'done' in event.text else None))),
           TimerAction(period=2.0, actions=[LogInfo(msg='two seconds have passed')]),
           RegisterEventHandler(OnShutdown(
               on_shutdown=[LogInfo(msg=['shutting down: ',
                                         LocalSubstitution('event.reason')])])),
       ])

.. code-block:: console

   $ ros2 launch events.launch.py
   [INFO] [setup-1]: process started with pid [12345]
   [INFO] [launch.user]: setup started
   [INFO] [setup-1]: process has finished cleanly [pid 12345]
   [INFO] [launch.user]: setup finished, starting worker
   [INFO] [worker-2]: process started with pid [12346]
   [worker-2] tick 1
   [worker-2] tick 2
   [INFO] [launch.user]: two seconds have passed
   [worker-2] tick 3
   [worker-2] done
   [INFO] [launch.user]: shutting down: worker is done
   [INFO] [worker-2]: process has finished cleanly [pid 12346]

- :class:`launch.event_handlers.OnProcessStart` and :class:`launch.event_handlers.OnProcessExit` start actions in sequence, here ``worker`` only after ``setup`` has finished.
- :class:`launch.event_handlers.OnProcessIO` receives the output of a process as bytes, in ``event.text``.
  The handler can also be a function, which returns the actions to run, or ``None``.
- :class:`launch.actions.TimerAction` runs actions after a delay.
- Emitting a :class:`launch.events.Shutdown` event stops the launch; :class:`launch.event_handlers.OnShutdown` reacts to it.
  :class:`launch.substitutions.LocalSubstitution` reads the event that triggered the handler, here its ``reason``.

Without ``target_action``, a handler matches the events of every process.
Event handlers are only available in Python launch files.

Respawning and required processes
---------------------------------

A process that is expected to keep running can be restarted when it exits, and a launch can be stopped as soon as an important process exits:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import ExecuteProcess, Shutdown
   
   
   def generate_launch_description():
       return LaunchDescription([
           ExecuteProcess(
               cmd=['sh', '-c', 'echo flaky started; sleep 0.5; exit 1'],
               name='flaky', output='screen',
               respawn=True, respawn_delay=1.0, respawn_max_retries=2),
           ExecuteProcess(
               cmd=['sleep', '6'], name='main',
               on_exit=Shutdown(reason='main exited')),
           ExecuteProcess(cmd=['sleep', '60'], name='helper'),
       ])

.. code-block:: console

   $ ros2 launch respawn.launch.py
   [INFO] [flaky-1]: process started with pid [12345]
   [INFO] [main-2]: process started with pid [12346]
   [INFO] [helper-3]: process started with pid [12347]
   [flaky-1] flaky started
   [ERROR] [flaky-1]: process has died [pid 12345, exit code 1, cmd 'sh -c echo flaky started; sleep 0.5; exit 1'].
   [INFO] [flaky-1]: process started with pid [12348]
   [flaky-1] flaky started
   [ERROR] [flaky-1]: process has died [pid 12348, exit code 1, cmd 'sh -c echo flaky started; sleep 0.5; exit 1'].
   [INFO] [flaky-1]: process started with pid [12349]
   [flaky-1] flaky started
   [ERROR] [flaky-1]: process has died [pid 12349, exit code 1, cmd 'sh -c echo flaky started; sleep 0.5; exit 1'].
   [INFO] [main-2]: process has finished cleanly [pid 12346]
   [INFO] [launch]: process[main-2] was required: shutting down launched system
   [INFO] [helper-3]: sending signal 'SIGINT' to process[helper-3]
   [ERROR] [helper-3]: process has died [pid 12347, exit code -2, cmd 'sleep 60'].

- ``respawn=True`` restarts the process every time it exits, after ``respawn_delay`` seconds, at most ``respawn_max_retries`` times (unlimited by default).
  A process is not respawned when it exits because the launch is shutting down.
- ``on_exit`` runs actions when the process exits, whatever the exit code.
  With :class:`launch.actions.Shutdown` the process is "required": when it exits, everything else is stopped.

In XML:

.. code-block:: xml

   <launch>
     <executable cmd="sh -c 'echo flaky started; sleep 0.5; exit 1'" name="flaky" output="screen"
                 respawn="true" respawn_delay="1.0" respawn_max_retries="2"/>
     <executable cmd="sleep 6" name="main" on_exit="shutdown"/>
     <executable cmd="sleep 60" name="helper"/>
   </launch>

Environment variables
---------------------

Processes inherit the environment of the launch, which can be changed with actions.
Like launch configurations, changes made inside a scoped :class:`launch.actions.GroupAction` are discarded when the group ends:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import (
       AppendEnvironmentVariable, ExecuteProcess, GroupAction, SetEnvironmentVariable)
   
   
   def show(name):
       return ExecuteProcess(
           cmd=['sh', '-c', 'echo GREETING=$GREETING SEARCH_PATH=$SEARCH_PATH'],
           name=name, output='screen')
   
   
   def generate_launch_description():
       return LaunchDescription([
           SetEnvironmentVariable('GREETING', 'hello'),
           SetEnvironmentVariable('SEARCH_PATH', '/opt/a'),
           GroupAction([
               SetEnvironmentVariable('GREETING', 'only in the group'),
               AppendEnvironmentVariable('SEARCH_PATH', '/opt/b'),
               show('inside'),
           ]),
           show('outside'),
           ExecuteProcess(
               cmd=['sh', '-c', 'echo GREETING=$GREETING'],
               additional_env={'GREETING': 'just for this process'},
               name='additional_env', output='screen'),
       ])

.. code-block:: console

   $ ros2 launch env.launch.py
   [inside-1] GREETING=only in the group SEARCH_PATH=/opt/a:/opt/b
   [outside-2] GREETING=hello SEARCH_PATH=/opt/a
   [additional_env-3] GREETING=just for this process

:class:`launch.actions.AppendEnvironmentVariable` adds to an existing value with the platform's path separator, or sets it if it is not set.
``additional_env`` adds variables for a single process, and ``env`` replaces its whole environment.
In XML:

.. code-block:: xml

   <launch>
     <set_env name="GREETING" value="hello"/>
     <set_env name="SEARCH_PATH" value="/opt/a"/>
     <group>
       <set_env name="GREETING" value="only in the group"/>
       <append_env name="SEARCH_PATH" value="/opt/b"/>
       <executable cmd="sh -c 'echo GREETING=$GREETING SEARCH_PATH=$SEARCH_PATH'" name="inside" output="screen"/>
     </group>
     <executable cmd="sh -c 'echo GREETING=$GREETING SEARCH_PATH=$SEARCH_PATH'" name="outside" output="screen"/>
     <executable cmd="sh -c 'echo GREETING=$GREETING'" name="additional_env" output="screen">
       <env name="GREETING" value="just for this process"/>
     </executable>
   </launch>

Repeating actions
-----------------

:class:`launch.actions.ForEach` repeats actions for each item of a list given as a launch argument.
The list is a semicolon-separated sequence of YAML mappings, and each mapping becomes the keyword arguments of a function:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import DeclareLaunchArgument, ForEach, LogInfo
   from launch.substitutions import LaunchConfiguration
   
   
   def spawn_robot(name, x=0):
       return [LogInfo(msg=f'spawning {name} at x={x}')]
   
   
   def generate_launch_description():
       return LaunchDescription([
           DeclareLaunchArgument('robots', default_value='{name: r1, x: 0};{name: r2, x: 2}'),
           ForEach(LaunchConfiguration('robots'), function=spawn_robot),
       ])

.. code-block:: console

   $ ros2 launch foreach.launch.py
   [INFO] [launch.user]: spawning r1 at x=0
   [INFO] [launch.user]: spawning r2 at x=2

   $ ros2 launch foreach.launch.py 'robots:={name: a};{name: b, x: 5}'
   [INFO] [launch.user]: spawning a at x=0
   [INFO] [launch.user]: spawning b at x=5

In XML the body of ``<for_each>`` is repeated, and ``$(for-var name default)`` reads each value:

.. code-block:: xml

   <launch>
     <arg name="robots" default="{name: r1, x: 0};{name: r2, x: 2}"/>
     <for_each values="$(var robots)">
       <log_info message="spawning $(for-var name) at x=$(for-var x 0)"/>
     </for_each>
   </launch>

:class:`launch.actions.ForLoop` is similar, but repeats actions a given number of times, with ``$(index name)`` as the iteration index.

Generating actions at run time
------------------------------

Substitutions are enough for most launch files, but sometimes the actions themselves depend on a value that is only known at run time.
:class:`launch.actions.OpaqueFunction` calls a Python function with the launch context while launching, and runs the actions it returns:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
   from launch.substitutions import LaunchConfiguration
   
   
   def start_workers(context):
       count = int(LaunchConfiguration('count').perform(context))
       return [
           ExecuteProcess(
               cmd=['echo', f'worker {i} of {count}'], name=f'worker_{i}', output='screen')
           for i in range(count)
       ]
   
   
   def generate_launch_description():
       return LaunchDescription([
           DeclareLaunchArgument('count', default_value='2'),
           OpaqueFunction(function=start_workers),
       ])

.. code-block:: console

   $ ros2 launch opaque.launch.py count:=3
   [worker_0-1] worker 0 of 3
   [worker_1-2] worker 1 of 3
   [worker_2-3] worker 2 of 3

``perform(context)`` evaluates a substitution to a string.
Since the function is opaque, ``ros2 launch --print`` and other introspection tools cannot show what it will do; prefer substitutions, conditions and ``ForEach`` when they are enough.
