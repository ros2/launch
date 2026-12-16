Getting started
===============

``launch_xml`` lets you write launch files in XML.
It reads the file and turns each XML tag into a launch action, like the ones you would create in a Python launch file.
The actions themselves come from ``launch`` and from packages like ``launch_ros``; ``launch_xml`` only provides the XML format.

This page assumes you know what actions, launch arguments and substitutions are.
If not, start with the `launch documentation <https://docs.ros.org/en/rolling/p/launch/>`_.

A first XML launch file
-----------------------

Save this as ``hello.launch.xml``:

.. code-block:: xml

   <launch>
     <arg name="message" default="Hello" description="Text to print"/>
     <log level="info" message="Starting the demo"/>
     <executable cmd="echo $(var message) from XML" output="screen"/>
   </launch>

- The root tag is always ``<launch>``.
- Each tag inside it is an action: ``<arg>`` declares a launch argument, ``<log>`` logs a message and ``<executable>`` runs a process.
- Attributes are the arguments of the action.
- ``$(var message)`` is a substitution: it is replaced by the value of the ``message`` argument when the action runs.

Run it with ``ros2 launch``:

.. code-block:: console

   $ ros2 launch hello.launch.xml
   [INFO] [launch]: All log files can be found below /home/user/.ros/log/...
   [INFO] [launch]: Default logging verbosity is set to INFO
   [INFO] [launch.user]: Starting the demo
   [INFO] [echo-1]: process started with pid [12346]
   [echo-1] Hello from XML
   [INFO] [echo-1]: process has finished cleanly [pid 12346]

Pass a value for the argument with ``name:=value``:

.. code-block:: console

   $ ros2 launch hello.launch.xml message:=Hi
   ...
   [echo-1] Hi from XML

``--show-args`` lists the arguments of the file, with their description and default value:

.. code-block:: console

   $ ros2 launch hello.launch.xml --show-args
   Arguments (pass arguments as '<name>:=<value>'):

       'message':
           Text to print
           (default: 'Hello')

File names
----------

A file is read as XML if its name ends in ``.launch.xml``, ``.xml`` or ``.launch``.
``.launch.xml`` is the usual choice, because it says both that the file is a launch file and that it is XML.

To install launch files from a package and run them with ``ros2 launch <package> <file>``, see `Installing launch files <https://docs.ros.org/en/rolling/p/launch_ros/user_docs/getting_started.html>`_ in the ``launch_ros`` documentation.

Including XML files
-------------------

``<include>`` includes another launch file, in any format.
``<arg>`` children pass values for its arguments:

.. code-block:: xml

   <!-- child.launch.xml -->
   <launch>
     <arg name="who" default="nobody"/>
     <log level="info" message="child says hi to $(var who)"/>
   </launch>

.. code-block:: xml

   <!-- parent.launch.xml -->
   <launch>
     <include file="$(dirname)/child.launch.xml">
       <arg name="who" value="parent"/>
     </include>
   </launch>

.. code-block:: console

   $ ros2 launch parent.launch.xml
   ...
   [INFO] [launch.user]: child says hi to parent

``$(dirname)`` is the directory of the current launch file, so the include works wherever it is run from.

A Python launch file can include an XML file too.
``IncludeLaunchDescription`` picks the format from the file name; to be explicit, use :class:`~launch_xml.launch_description_sources.XMLLaunchDescriptionSource`:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import IncludeLaunchDescription
   from launch.substitutions import PathJoinSubstitution, ThisLaunchFileDir
   from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


   def generate_launch_description():
       return LaunchDescription([
           IncludeLaunchDescription(
               XMLLaunchDescriptionSource(
                   PathJoinSubstitution([ThisLaunchFileDir(), 'child.launch.xml'])),
               launch_arguments={'who': 'Python'}.items()),
       ])

.. code-block:: console

   $ ros2 launch from_python.launch.py
   ...
   [INFO] [launch.user]: child says hi to Python

ROS nodes
---------

Tags for ROS, like ``<node>``, ``<param>`` or ``<remap>``, come from ``launch_ros``.
They are written in the same way:

.. code-block:: xml

   <launch>
     <node pkg="demo_nodes_cpp" exec="talker"/>
     <node pkg="demo_nodes_cpp" exec="listener"/>
   </launch>

See the `launch_ros documentation <https://docs.ros.org/en/rolling/p/launch_ros/>`_ for all of them.

Where to go next
----------------

- :doc:`syntax` explains how tags and attributes are read: types, lists, substitutions and escaping.
- :doc:`reference` lists every tag and substitution provided by ``launch``, with its attributes.
- :doc:`writing_tags` shows how to add your own tag.
- The `launch tutorials <https://docs.ros.org/en/rolling/p/launch/user_docs/tutorials.html>`_ cover arguments, conditions, includes and events, with examples in Python and XML.
