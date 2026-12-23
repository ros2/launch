Getting started
===============

This page walks through a first launch file, shows it in the three supported formats, and runs it both with ``ros2 launch`` and from a plain Python script.

A launch file describes what to run and how: which processes to start, which arguments they take, and how to react to events like a process exiting.
``launch`` itself is independent of ROS; ``launch_ros`` adds ROS specific actions such as ``Node`` on top of it.

A first launch file
-------------------

Save this as ``hello.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
   from launch.substitutions import LaunchConfiguration
   
   
   def generate_launch_description():
       message = LaunchConfiguration('message')
       return LaunchDescription([
           DeclareLaunchArgument(
               'message',
               default_value='Hello from launch',
               description='Text printed by echo'),
           LogInfo(msg=['Starting echo with: ', message]),
           ExecuteProcess(cmd=['echo', message], output='screen'),
       ])

``generate_launch_description()`` returns a :class:`launch.LaunchDescription` with three actions:

- :class:`launch.actions.DeclareLaunchArgument` declares an argument called ``message`` with a default value.
- :class:`launch.actions.LogInfo` logs a message. The message is a list, which is concatenated when the action runs.
- :class:`launch.actions.ExecuteProcess` runs ``echo``. ``output='screen'`` prints its output in the terminal.

The value of the argument is read with the :class:`launch.substitutions.LaunchConfiguration` substitution.
Substitutions are evaluated when the action runs, not when the launch description is created, which is why the argument can be used before it has a value.

Running it with ``ros2 launch``
---------------------------------

``ros2 launch`` is provided by the ``ros2launch`` package.
It accepts a path to a launch file, or a package name followed by the name of a launch file installed by that package:

.. code-block:: console

   $ ros2 launch hello.launch.py
   [INFO] [launch]: All log files can be found below ~/.ros/log/...
   [INFO] [launch]: Default logging verbosity is set to INFO
   [INFO] [launch.user]: Starting echo with: Hello from launch
   [INFO] [echo-1]: process started with pid [12345]
   [echo-1] Hello from launch
   [INFO] [echo-1]: process has finished cleanly [pid 12345]

Arguments are passed as ``name:=value``:

.. code-block:: console

   $ ros2 launch hello.launch.py message:=Hi
   ...
   [INFO] [launch.user]: Starting echo with: Hi
   [INFO] [echo-1]: process started with pid [12346]
   [echo-1] Hi
   [INFO] [echo-1]: process has finished cleanly [pid 12346]

and ``--show-args`` lists the declared arguments without running anything:

.. code-block:: console

   $ ros2 launch hello.launch.py --show-args
   Arguments (pass arguments as '<name>:=<value>'):

       'message':
           Text printed by echo
           (default: 'Hello from launch')

Once every process has exited and nothing else is pending, the launch service shuts down by itself.
Long running processes are stopped with ctrl-c; see :doc:`signal_handling` for what happens then.

XML and YAML launch files
-------------------------

The same launch description can be written in XML, if ``launch_xml`` is installed:

.. code-block:: xml

   <launch>
     <arg name="message" default="Hello from launch" description="Text printed by echo"/>
     <log_info message="Starting echo with: $(var message)"/>
     <executable cmd="echo $(var message)" output="screen"/>
   </launch>

or in YAML, if ``launch_yaml`` is installed:

.. code-block:: yaml

   launch:
   - arg:
       name: message
       default: Hello from launch
       description: Text printed by echo
   - log_info:
       message: "Starting echo with: $(var message)"
   - executable:
       cmd: echo $(var message)
       output: screen

Both are run in the same way, e.g. ``ros2 launch hello.launch.xml message:=Hi``, and produce the same output.
In these formats substitutions are written as ``$(name arguments...)``, so ``$(var message)`` is the equivalent of ``LaunchConfiguration('message')``.
The tag for each action and substitution is listed in :doc:`reference`.

Python launch files can do anything Python can do, which makes them the most flexible format.
XML and YAML files are shorter and easier to read, and they can include and be included by Python launch files.

Running a launch file from Python
---------------------------------

``ros2 launch`` is a thin wrapper around :class:`launch.LaunchService`.
A Python program can use it directly to run a launch file, e.g. ``run_hello.py``:

.. code-block:: python

   import sys
   
   from launch import LaunchService
   from launch.actions import IncludeLaunchDescription
   from launch.launch_description_sources import AnyLaunchDescriptionSource
   
   
   def main():
       service = LaunchService(argv=sys.argv[1:])
       service.include_launch_description(
           IncludeLaunchDescription(
               AnyLaunchDescriptionSource('hello.launch.py'),
               launch_arguments={'message': 'Hi from a script'}.items()))
       return service.run()
   
   
   if __name__ == '__main__':
       sys.exit(main())

.. code-block:: console

   $ python3 run_hello.py
   [INFO] [launch]: All log files can be found below ~/.ros/log/...
   [INFO] [launch]: Default logging verbosity is set to INFO
   [INFO] [launch.user]: Starting echo with: Hi from a script
   [INFO] [echo-1]: process started with pid [12347]
   [echo-1] Hi from a script
   [INFO] [echo-1]: process has finished cleanly [pid 12347]

:class:`launch.launch_description_sources.AnyLaunchDescriptionSource` picks the right parser from the file extension.
A :class:`launch.LaunchDescription` built in Python can also be passed to :meth:`launch.LaunchService.include_launch_description` directly.
:meth:`launch.LaunchService.run` has to be called from the main thread, because it installs signal handlers.

Next steps
----------

- :doc:`tutorials` covers arguments, conditions, includes, events and more, with examples in Python and XML.
- :doc:`architecture` explains the concepts behind launch descriptions, events and the launch service.
- :doc:`reference` lists every action and substitution, with its XML and YAML name.
