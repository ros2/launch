Writing your own tags
=====================

Any launch action can be used from XML once it is *exposed* with a tag name.
This page writes a small ``say`` action, exposes it as ``<say>``, and installs it so that ``ros2 launch`` finds it.

The parse method is not specific to XML: it reads attributes through the :class:`launch.frontend.Entity` interface, so the same tag also works in YAML launch files.

The action
----------

Create an ``ament_python`` package called ``my_launch_extension`` with this file in ``my_launch_extension/say.py``:

.. code-block:: python

   from typing import List

   from launch import Action
   from launch.frontend import expose_action
   import launch.logging
   from launch.utilities import normalize_to_list_of_substitutions
   from launch.utilities import perform_substitutions


   @expose_action('say')
   class Say(Action):
       """Log a message once for each prefix."""

       def __init__(self, *, message, prefixes=None, **kwargs):
           super().__init__(**kwargs)
           self.__message = normalize_to_list_of_substitutions(message)
           self.__prefixes = prefixes or ['']
           self.__logger = launch.logging.get_logger('say')

       @classmethod
       def parse(cls, entity, parser):
           # The base class parses the `if` and `unless` attributes.
           _, kwargs = super().parse(entity, parser)
           # Required attribute, which can contain substitutions.
           kwargs['message'] = parser.parse_substitution(entity.get_attr('message'))
           # Optional list attribute.
           prefixes = entity.get_attr('prefixes', data_type=List[str], optional=True)
           if prefixes is not None:
               kwargs['prefixes'] = prefixes
           return cls, kwargs

       def execute(self, context):
           message = perform_substitutions(context, self.__message)
           for prefix in self.__prefixes:
               self.__logger.info(prefix + message)

- :func:`launch.frontend.expose_action` registers the ``parse`` method of the class under the tag name ``say``.
- ``parse`` receives the :class:`~launch.frontend.Entity` for the tag and the :class:`~launch.frontend.Parser`.
  It returns the class to create and the keyword arguments for its constructor.
- ``super().parse()`` must be called, so that ``if`` and ``unless`` work.
- Attribute values that can contain substitutions are passed through ``parser.parse_substitution()``, and are only performed in ``execute``.

Import the action in ``my_launch_extension/__init__.py``, so that loading the package exposes the tag:

.. code-block:: python

   from .say import Say

   __all__ = ['Say']

Registering the package
-----------------------

``launch`` imports the modules listed in the ``launch.frontend.launch_extension`` entry point group before parsing a file.
Add the entry point in ``setup.py``:

.. code-block:: python

   setup(
       name='my_launch_extension',
       # ...
       entry_points={
           'launch.frontend.launch_extension': [
               'my_launch_extension = my_launch_extension',
           ],
       },
   )

and an ``exec_depend`` on ``launch`` in ``package.xml``.
Build and source the workspace:

.. code-block:: console

   $ colcon build --packages-select my_launch_extension
   $ source install/setup.bash

Using the tag
-------------

.. code-block:: xml

   <launch>
     <let name="robot" value="r2"/>
     <say message="hello from $(var robot)"/>
     <say message="ready" prefixes="left: ,right: " prefixes-sep=","/>
   </launch>

.. code-block:: console

   $ ros2 launch say.launch.xml
   [INFO] [launch]: All log files can be found below ...
   [INFO] [launch]: Default logging verbosity is set to INFO
   [INFO] [say]: hello from r2
   [INFO] [say]: left: ready
   [INFO] [say]: right: ready

Without the package installed, or without the entry point, the tag is unknown:

.. code-block:: text

   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Caught multiple exceptions when trying to load file of format [xml]:
    - RuntimeError: Unrecognized entity of the type: say

Reading attributes
------------------

:meth:`Entity.get_attr() <launch_xml.Entity.get_attr>` reads an attribute and converts it to ``data_type``:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - ``data_type``
     - Result for ``attr="..."``
   * - ``str`` (default)
     - The text as written.
   * - ``int``, ``float``, ``bool``
     - The converted value; see below for text that can't be converted.
   * - ``List[int]`` and other lists
     - A list, from ``attr-sep`` or YAML list syntax (see :doc:`syntax`).
   * - ``None``
     - The text read as YAML, e.g. ``2`` is an int and ``true`` a bool.
   * - ``List[Entity]``
     - The child tags named ``attr``, as entities.

Other arguments:

- ``optional=True`` returns ``None`` if the attribute is missing, instead of raising ``AttributeError``.
- ``can_be_str`` (``True`` by default) returns the text as it is when it can't be converted to ``data_type``.
  This lets the attribute contain a substitution, which ``parser.parse_if_substitutions()`` then parses.
  Use ``can_be_str=False`` to raise an error instead.

For example, an attribute that takes a number or a substitution, like ``period`` in ``<timer>``:

.. code-block:: python

   period = entity.get_attr('period', data_type=float, can_be_str=True)
   kwargs['period'] = parser.parse_if_substitutions(period)

With ``prefixes="a,b"`` and no ``prefixes-sep``, the text is not a list and loading fails:

.. code-block:: text

   TypeError: Attribute 'prefixes' of Entity 'say' expected to be of type 'typing.List[str]'. 'a,b' can not be converted to one of those types

Child tags
----------

Child tags with data are read with ``data_type=List[Entity]``, and each one with ``get_attr``:

.. code-block:: python

   env = entity.get_attr('env', data_type=List[Entity], optional=True)
   if env is not None:
       kwargs['additional_env'] = {
           tuple(parser.parse_substitution(e.get_attr('name'))):
           parser.parse_substitution(e.get_attr('value'))
           for e in env
       }
       for e in env:
           e.assert_entity_completely_parsed()

Child tags that are actions are read with :attr:`entity.children <launch_xml.Entity.children>` and ``parser.parse_action()``:

.. code-block:: python

   kwargs['actions'] = [parser.parse_action(child) for child in entity.children]

After ``parse`` returns, ``launch`` checks that every attribute and child tag of the entity was read, and reports the rest as unexpected.
Child entities read with ``List[Entity]`` are not checked automatically; call ``assert_entity_completely_parsed()`` on them, as above.
