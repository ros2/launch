XML syntax
==========

This page explains how ``launch_xml`` reads a launch file: how tags become actions, how attribute values are typed, and how substitutions and escaping work.

From tags to actions
--------------------

.. image:: images/parse_flow.png
   :alt: The XML file is loaded into Entity objects, the parser looks up the parse method exposed for each tag, which creates the launch action that the launch service runs.

When a launch file is loaded:

1. :meth:`launch_xml.Parser.load` reads the file with Python's ``xml.etree`` and wraps the root ``<launch>`` tag in a :class:`launch_xml.Entity`.
2. For each child tag, the parser looks up the action exposed with that tag name, e.g. ``executable`` for :class:`launch.actions.ExecuteProcess`.
3. The ``parse`` method of that action reads the attributes and child tags it knows, and returns the arguments for the action.
4. The action is created, and runs later, when the launch service visits it.
   Substitutions are only performed at that point, not when the file is read.

The attributes of a tag are not always named like the Python arguments, e.g. ``<log>`` uses ``message`` for ``msg``.
:doc:`reference` lists the attributes of every tag.

Unknown tags, unknown attributes and missing attributes are errors, reported before anything runs:

.. code-block:: xml

   <log level="info" message="x" colour="red"/>

.. code-block:: text

   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Caught multiple exceptions when trying to load file of format [xml]:
    - ValueError: Unexpected attribute(s) found in `log`: {'colour'}
    - SyntaxError: invalid syntax (t.launch.xml, line 1)

The first line after the error is the one that matters.
The ``SyntaxError`` comes from also trying to load the file as a Python launch file, and can be ignored.

Comments are allowed anywhere, and text inside a tag is ignored.

Conditions
----------

Every action accepts an ``if`` or an ``unless`` attribute, but not both.
Its value is evaluated when the action runs, and must be ``true``, ``false`` (in any case), ``1`` or ``0``.

.. code-block:: xml

   <launch>
     <let name="on" value="true"/>
     <log level="info" if="$(var on)" message="shown"/>
     <log level="info" unless="$(var on)" message="hidden"/>
   </launch>

.. code-block:: text

   [INFO] [launch.user]: shown

Child tags
----------

Child tags are used in two ways, depending on the parent tag.

**Actions inside an action.**
``<group>``, ``<timer>``, ``<for>`` and ``<for_each>`` contain other actions:

.. code-block:: xml

   <timer period="0.5">
     <log level="info" message="timer fired"/>
   </timer>

**Data for the parent.**
Some tags take lists of values as child tags.
These child tags are not actions, and they don't accept ``if`` or ``unless``:

.. code-block:: xml

   <executable cmd="printenv GREETING" output="screen">
     <env name="GREETING" value="hello"/>
   </executable>

- ``<env name="" value=""/>`` in ``<executable>`` and ``<rep_env>``.
- ``<arg name="" value=""/>`` (or ``<let>``) in ``<include>``.
- ``<keep name="" value=""/>`` in ``<group>`` and ``<reset>``.
- ``<choice value=""/>`` in ``<arg>``.

Attribute types
---------------

XML attributes are always text.
Each action decides the type of each attribute, and ``launch_xml`` converts the text to that type:

.. list-table::
   :header-rows: 1
   :widths: 20 45 35

   * - Type
     - Valid values
     - Example
   * - text
     - Any text; may contain substitutions.
     - ``message="Hi $(var name)"``
   * - bool
     - ``true``, ``false``, ``1``, ``0`` (any YAML boolean).
     - ``shell="true"``
   * - integer
     - A whole number.
     - ``respawn_max_retries="3"``
   * - float
     - A number.
     - ``sigterm_timeout="2.5"``

Most typed attributes also accept a substitution, which is resolved when the action runs, e.g. ``<timer period="$(var delay)">``.
A few need a literal value, because they are used while the file is read:
``shell`` and ``emulate_tty`` in ``<executable>``, ``scoped`` and ``forwarding`` in ``<group>``, and the numbers of ``<executable>``.
The :doc:`reference` marks them as *literal*.
A substitution there fails when the file is loaded:

.. code-block:: text

   TypeError: Attribute 'shell' of Entity 'executable' expected to be of type '<class 'bool'>'. '$(var sh)' can not be converted to one of those types

Lists
-----

Some attributes take a list, e.g. ``value`` in the ``<param>`` tag of ``launch_ros``.
A list can be written in two ways:

- As a YAML list: ``value="[1, 2, 3]"``.
- As text with a separator, given in an attribute with the same name and ``-sep`` appended: ``value="1,2,3" value-sep=","``.
  The separator can be any text, e.g. ``", "`` or ``" "``.

Without ``-sep``, ``"1,2,3"`` is a single text value, not a list.

Substitutions
-------------

A substitution is written ``$(name arg1 arg2 ...)``, and can appear anywhere in an attribute value, mixed with text:

.. code-block:: xml

   <let name="count" value="3"/>
   <log level="info" message="count is $(var count), plus one is $(eval '$(var count) + 1')"/>

.. code-block:: text

   [INFO] [launch.user]: count is 3, plus one is 4

- Arguments are separated by single spaces.
- An argument with spaces must be quoted, with single quotes (``'two words'``) or with double quotes written as ``&quot;``.
- Substitutions can be nested, also inside quoted arguments, as in ``$(eval '$(var count) + 1')``.

The substitutions provided by ``launch`` are listed in :doc:`reference`.

Escaping
--------

Two kinds of escaping apply, one after the other.

First, the XML rules.
Inside an attribute, ``<``, ``&`` and the quote that delimits the attribute must be written as ``&lt;``, ``&amp;`` and ``&quot;`` (or ``&apos;``); ``>`` can be written as ``&gt;``.
New lines and tabs in an attribute value become spaces; to keep a new line, write ``&#10;``.

Then, the substitution rules.
A backslash makes the next character literal: ``\$(var count)`` is the text ``$(var count)``, and ``\\`` is a single backslash.
A single backslash before any other character is removed.

.. code-block:: xml

   <launch>
     <let name="count" value="3"/>
     <log level="info" message="greater than 2: $(eval '$(var count) &gt; 2')"/>
     <log level="info" message="literal: \$(var count)"/>
     <log level="info" message="backslash: a\\b and a\b"/>
     <log level="info" message="quotes: &quot;double&quot; and 'single'"/>
   </launch>

.. code-block:: text

   [INFO] [launch.user]: greater than 2: True
   [INFO] [launch.user]: literal: $(var count)
   [INFO] [launch.user]: backslash: a\b and ab
   [INFO] [launch.user]: quotes: "double" and 'single'

Command lines
-------------

The ``cmd`` attribute of ``<executable>`` is split into arguments like a shell would do, but without running a shell:
quotes group words, and the result of a substitution is always a single argument, even if it has spaces.

.. code-block:: xml

   <launch>
     <let name="words" value="two words"/>
     <executable cmd="printf [%s] one 'quoted arg' $(var words)" output="screen"/>
   </launch>

.. code-block:: text

   [printf-1] [one][quoted arg][two words]

To use shell features like pipes or ``$VARIABLES``, add ``shell="true"``.
