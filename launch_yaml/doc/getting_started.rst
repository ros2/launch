Getting started
===============

``launch_yaml`` lets you write launch files in YAML.
It reads a YAML file and turns it into the same actions that a Python launch file creates, so a YAML launch file can do the same things as an XML one: declare arguments, start processes, group actions, include other launch files, and so on.

``launch_yaml`` registers itself with `launch <https://docs.ros.org/en/rolling/p/launch/>`__ when it is installed, so files ending in ``.launch.yaml`` or ``.launch.yml`` can be run with ``ros2 launch`` and included from launch files written in any format.

A first YAML launch file
------------------------

Save this as ``hello.launch.yaml``:

.. code-block:: yaml

   launch:
   - arg:
       name: greeting
       default: hello
   - log:
       level: info
       message: "$(var greeting) from YAML"
   - executable:
       cmd: echo $(var greeting) world
       output: screen

It declares a ``greeting`` argument, logs a message and runs ``echo``.
``$(var greeting)`` is a substitution: it is replaced by the value of the argument when the launch file runs.

Run it with ``ros2 launch``:

.. code-block:: console

   $ ros2 launch hello.launch.yaml
   [INFO] [launch]: All log files can be found below <log dir>
   [INFO] [launch]: Default logging verbosity is set to INFO
   [INFO] [launch.user]: hello from YAML
   [INFO] [echo-1]: process started with pid [12345]
   [echo-1] hello world
   [INFO] [echo-1]: process has finished cleanly [pid 12345]

Arguments are passed as ``name:=value``:

.. code-block:: console

   $ ros2 launch hello.launch.yaml greeting:=hi
   ...
   [INFO] [launch.user]: hi from YAML
   [INFO] [echo-1]: process started with pid [12345]
   [echo-1] hi world
   [INFO] [echo-1]: process has finished cleanly [pid 12345]

``--show-args`` lists the arguments a launch file declares:

.. code-block:: console

   $ ros2 launch hello.launch.yaml --show-args
   Arguments (pass arguments as '<name>:=<value>'):

       'greeting':
           no description given
           (default: 'hello')

How the file is organized
-------------------------

The file has a single root key, ``launch``, which holds a list.
Each item of the list is one *entity*: a mapping with a single key, the entity type (``arg``, ``log``, ``executable``...), whose value holds the keys of that entity.

Some entities contain other entities.
A ``group`` lists them under ``children``, and an ``executable`` lists the environment variables it sets under ``env``:

.. code-block:: yaml

   launch:
   - arg:
       name: robot
       default: r1
   - group:
       scoped: true
       children:
       - executable:
           cmd: bash -c "echo $ROBOT is $COLOR"
           output: screen
           env:
           - name: ROBOT
             value: $(var robot)
           - name: COLOR
             value: red

``launch_yaml`` reads it as this tree of entities:

.. image:: images/entity_tree.png
   :alt: The launch entity has an arg and a group as children; the group has an executable as child; the executable has two env entities under its env key.

Running it prints ``r1 is red``:

.. code-block:: console

   $ ros2 launch tree.launch.yaml
   ...
   [INFO] [bash-1]: process started with pid [12345]
   [bash-1] r1 is red
   [INFO] [bash-1]: process has finished cleanly [pid 12345]

:doc:`writing` explains these rules in detail, including how YAML types and quoting affect the values.

How a YAML launch file is loaded
--------------------------------

When ``ros2 launch`` (or an ``include``) gets a ``.launch.yaml`` file, ``launch`` asks ``launch_yaml`` to load it:

.. image:: images/parse_flow.png
   :alt: The YAML file is loaded with yaml.safe_load, wrapped in launch_yaml Entity objects, and each entity is parsed by the action registered for its type into a LaunchDescription.

#. ``launch_yaml.Parser`` loads the file with ``yaml.safe_load``, so any valid YAML works, including comments, anchors and multi-line strings.
#. Each entity is wrapped in a ``launch_yaml.Entity``, which gives access to its keys with ``get_attr()`` and to the entities it contains with ``children``.
#. The entity type selects the action that parses it: ``arg`` is parsed by ``DeclareLaunchArgument``, ``executable`` by ``ExecuteProcess``, and so on.
   Each action reads its keys, checks their types and parses the ``$(...)`` substitutions.
   A key the action does not read is reported as an error, which catches typos.
#. The actions form a ``LaunchDescription``, which runs exactly like one written in Python.

Because the entity types come from the actions themselves, YAML launch files can use the actions of any installed package that supports XML and YAML, such as the ``node`` and ``set_parameter`` entities of `launch_ros <https://docs.ros.org/en/rolling/p/launch_ros/>`__.

Using YAML together with other formats
--------------------------------------

A YAML launch file can include a launch file in any format with ``include``:

.. code-block:: yaml

   launch:
   - include:
       file: $(dirname)/python_part.launch.py
       arg:
       - name: greeting
         value: hey

where ``python_part.launch.py`` is:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import LogInfo
   from launch.substitutions import LaunchConfiguration


   def generate_launch_description():
       return LaunchDescription([
           LogInfo(msg=['Python file included with greeting=', LaunchConfiguration('greeting')]),
       ])

.. code-block:: console

   $ ros2 launch include_python.launch.yaml
   ...
   [INFO] [launch.user]: Python file included with greeting=hey

``$(dirname)`` is the directory of the current launch file, so the path works from any working directory.

A Python launch file can include a YAML one with ``YAMLLaunchDescriptionSource``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import IncludeLaunchDescription
   from launch.substitutions import PathJoinSubstitution, ThisLaunchFileDir
   from launch_yaml.launch_description_sources import YAMLLaunchDescriptionSource


   def generate_launch_description():
       return LaunchDescription([
           IncludeLaunchDescription(
               YAMLLaunchDescriptionSource(
                   PathJoinSubstitution([ThisLaunchFileDir(), 'hello.launch.yaml'])),
               launch_arguments={'greeting': 'hola'}.items()),
       ])

.. code-block:: console

   $ ros2 launch from_python.launch.py
   ...
   [INFO] [launch.user]: hola from YAML
   [INFO] [echo-1]: process started with pid [12345]
   [echo-1] hola world
   [INFO] [echo-1]: process has finished cleanly [pid 12345]

``AnyLaunchDescriptionSource`` from ``launch.launch_description_sources`` also works: it picks the format from the file name.

Where to go next
----------------

- :doc:`writing`: entities and children, value types, quoting, substitutions, reuse with anchors, reading errors and the differences with XML.
- :doc:`reference`: every entity provided by ``launch`` with its keys, and the Python API for writing actions that support YAML.
- The `launch documentation <https://docs.ros.org/en/rolling/p/launch/>`__ explains what each action does, with examples in Python, XML and YAML.
- The `launch_ros documentation <https://docs.ros.org/en/rolling/p/launch_ros/>`__ covers the ROS specific entities, such as ``node``.
