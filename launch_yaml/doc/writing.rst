Writing YAML launch files
=========================

This page explains how YAML launch files are written: how entities and their children are laid out, how YAML types and quoting affect the values, and how YAML launch files differ from XML ones.
What each action does is explained in the `launch documentation <https://docs.ros.org/en/rolling/p/launch/>`__, and :doc:`reference` lists the keys of every entity.

Entities and children
---------------------

The root of the file is a mapping with a single key, ``launch``, whose value is the list of entities to run.
Every item of a list of entities is a mapping with exactly one key, the entity type.
The value of that key can take four forms:

.. code-block:: yaml

   launch:
   # Keys only.
   - log_info:
       message: keys only
   # Only children: the value is the list of children.
   - group:
     - log_info:
         message: only children
   # Keys and children: the children go under the `children` key.
   - group:
       scoped: false
       children:
       - let:
           name: color
           value: red
   # No keys and no children: an empty mapping.
   - reset_env: {}
   # Flow style is also YAML.
   - log_info: {message: "flow style, color=$(var color)"}

.. code-block:: console

   $ ros2 launch forms.launch.yaml
   ...
   [INFO] [launch.user]: keys only
   [INFO] [launch.user]: only children
   [INFO] [launch.user]: flow style, color=red

- A mapping with the keys of the entity, e.g. ``message`` for ``log_info``.
- A list, when the entity has children and no keys, e.g. a ``group`` with default options.
- A mapping with the keys and a ``children`` key holding the list of children.
- An empty mapping, ``{}``, when the entity has neither keys nor children, e.g. ``reset_env``.
  Leaving the value empty (``- reset_env:``) makes it ``null`` in YAML, which is not accepted.

An item with two keys, e.g. ``log_info`` and ``log_warning`` in the same item, is reported as ``Subentities must be a dictionary with only one key, which is the entity type``.

Some keys hold a list of small entities instead of a single value: the ``env`` of an ``executable``, the ``arg`` of an ``include`` and the ``keep`` of a ``group``.
Each item of these lists is a mapping with ``name`` and ``value``, without an entity type:

.. code-block:: yaml

   launch:
   - arg:
       name: robot
       default: r1
   - executable:
       cmd: bash -c "echo hello from $ROBOT"
       output: screen
       env:
       - name: ROBOT
         value: $(var robot)

The root ``launch`` can also take a ``deprecated`` key, which prints a warning every time the file is used.
The entities then go under ``children``:

.. code-block:: yaml

   launch:
     deprecated: Use new.launch.yaml instead
     children:
     - log_info:
         message: still works

.. code-block:: console

   $ ros2 launch old.launch.yaml
   ...
   [WARNING] [root]: launch file [old.launch.yaml] is deprecated: Use new.launch.yaml instead
   [INFO] [launch.user]: still works

Values and types
----------------

YAML gives every value a type: ``hello`` and ``"3"`` are strings, ``3`` is an integer, ``2.5`` is a float and ``true`` is a boolean.
``launch_yaml`` keeps these types and checks them against what each key expects, without converting between them.

Most keys expect a string, because they can contain substitutions.
An unquoted number or boolean in one of these keys is an error:

.. code-block:: yaml

   launch:
   - let:
       name: retries
       value: 3

.. code-block:: console

   $ ros2 launch types_error.launch.yaml
   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Caught multiple exceptions when trying to load file of format [yaml]:
    - TypeError: Attribute 'value' of Entity 'let' expected to be of type '<class 'str'>', got '<class 'int'>'
    - SyntaxError: invalid syntax (types_error.launch.yaml, line 1)

Quote these values to make them strings.
Some keys expect a boolean or a number instead, and these are written without quotes:

.. code-block:: yaml

   launch:
   - arg:
       name: use_gui
       default: "true"
   - let:
       name: retries
       value: "3"
   - let:
       name: version
       value: "1.10"
   - group:
       scoped: false
       children:
       - log_info:
           message: "use_gui=$(var use_gui) retries=$(var retries) version=$(var version)"
   - timer:
       period: 0.5
       children:
       - executable:
           cmd: "true"
           name: quoted_command
           shell: false
           respawn: "false"

.. code-block:: console

   $ ros2 launch types_ok.launch.yaml
   ...
   [INFO] [launch.user]: use_gui=true retries=3 version=1.10

The keys that are not strings are:

- **Boolean only**: ``scoped`` and ``forwarding`` of ``group``, ``shell`` and ``emulate_tty`` of ``executable``.
  They do not accept substitutions, and ``"false"`` in quotes is an error.
- **Boolean, or a string with a substitution**: ``prepend`` of ``append_env`` and ``cancel_on_shutdown`` of ``timer``, e.g. ``prepend: $(var first)``.
- **Number, or a string with a substitution**: ``period`` of ``timer``, e.g. ``period: 2`` or ``period: $(var delay)``.
- **Number**: ``respawn_delay``, ``sigterm_timeout`` and ``sigkill_timeout`` of ``executable``.
- **Integer, or a string with an integer**: ``respawn_max_retries`` of ``executable``.

Some string keys hold a boolean or a number, and still need quotes: ``respawn: "true"``, ``len: "3"`` of ``for``, and the ``default`` of ``arg`` and ``bool_arg``.
:doc:`reference` gives the type of every key.

YAML converts more values than you may expect:

- ``true``, ``false``, ``yes``, ``no``, ``on`` and ``off`` are booleans, written in lowercase, capitalized (``Yes``) or uppercase (``OFF``).
- Numbers lose their formatting: ``1.10`` is the float ``1.1`` and ``0x10`` is the integer ``16``.
- ``2026-12-16`` is a date, and ``~`` and ``null`` are ``null``.

Quote these values when you mean the text, e.g. ``default: "off"`` or ``value: "1.10"``.

Quoting
-------

Values can be written without quotes, in single quotes or in double quotes.
Quotes are needed when the value contains characters that YAML would read differently:

.. code-block:: yaml

   launch:
   - let:
       name: count
       value: "3"
   - log_info:
       message: "Status: ok"
   - log_info:
       message: value # a comment
   - log_info:
       message: value#not a comment
   - log_info:
       message: 'single quotes keep "double quotes" and $(var count)'
   - log_info:
       message: "double quotes need \"escapes\""
   - log_info:
       message: $(eval '$(var count) * 2')

.. code-block:: console

   $ ros2 launch quoting.launch.yaml
   ...
   [INFO] [launch.user]: Status: ok
   [INFO] [launch.user]: value
   [INFO] [launch.user]: value#not a comment
   [INFO] [launch.user]: single quotes keep "double quotes" and 3
   [INFO] [launch.user]: double quotes need "escapes"
   [INFO] [launch.user]: 6

- A colon followed by a space (``Status: ok``) starts a mapping, so the value must be quoted.
  Without quotes YAML reports ``mapping values are not allowed here``.
- A ``#`` after a space starts a comment; a ``#`` inside a word does not.
- A value that starts with one of ``{ [ * & ! | > ' " % @ ` #`` must be quoted.
  ``$`` is not special, so ``message: $(var name)`` works without quotes.
- Quotes only count at the start of the value.
  In ``cmd: bash -c "echo hi"`` the double quotes are part of the text, and are handled later when the command line is split into arguments.
- Inside single quotes everything is literal, and a single quote is written twice (``''``).
  Inside double quotes, ``\"`` and ``\\`` are escapes.

Substitutions
-------------

Substitutions are written as ``$(name arguments...)`` inside any string value, and can be nested, e.g. ``$(eval '$(var count) * 2')``.
They work exactly as in XML; the list of substitutions is in the `launch reference <https://docs.ros.org/en/rolling/p/launch/user_docs/reference.html>`__.

Arguments that contain spaces are quoted with single quotes inside the substitution.
When the whole value also needs YAML quotes, use double quotes outside, as in ``"$(eval '\"$(var count)\" == \"3\"')"``, or single quotes outside and two single quotes for each quote inside.

In the ``cmd`` of an ``executable``, quotes cannot contain a substitution:

.. code-block:: yaml

   launch:
   - arg:
       name: robot
       default: r1
   - executable:
       cmd: bash -c "echo hello from $(var robot)"
       output: screen

.. code-block:: console

   $ ros2 launch cmd_quote_error.launch.yaml
   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Caught multiple exceptions when trying to load file of format [yaml]:
    - ValueError: No closing quotation
    - SyntaxError: invalid syntax (cmd_quote_error.launch.yaml, line 1)

The text before and after each substitution is split into arguments separately, so a quote opened before ``$(var robot)`` is never closed.
Pass the value through an environment variable instead, as in the ``cmd_env.launch.yaml`` example above:

.. code-block:: console

   $ ros2 launch cmd_env.launch.yaml
   ...
   [INFO] [bash-1]: process started with pid [12345]
   [bash-1] hello from r1
   [INFO] [bash-1]: process has finished cleanly [pid 12345]

Reusing values and long commands
--------------------------------

YAML anchors (``&name``), aliases (``*name``) and merge keys (``<<:``) work, because the file is loaded as plain YAML first.
Folded strings (``>-``) join several lines into one, which is handy for long commands:

.. code-block:: yaml

   launch:
   - executable: &echo_defaults
       cmd: echo first
       name: first
       output: screen
       sigterm_timeout: 2.0
   - executable:
       <<: *echo_defaults
       cmd: echo second
       name: second
   - executable:
       cmd: >-
         bash -c
         "echo a long command
         folded into one line"
       output: screen
       name: folded

.. code-block:: console

   $ ros2 launch anchors.launch.yaml
   ...
   [first-1] first
   [second-2] second
   [folded-3] a long command folded into one line

The second ``executable`` takes all the keys of the first one and replaces ``cmd`` and ``name``.

Reading errors
--------------

When a launch file fails to load, ``launch`` tries every format it knows and prints the error of each one.
For a ``.launch.yaml`` file the first error is the one from ``launch_yaml``; the ``SyntaxError`` that follows comes from trying to read the file as Python, and can be ignored.

Keys that the entity does not use are reported, which catches typos:

.. code-block:: yaml

   launch:
   - log_info:
       message: hi
       mesage: typo

.. code-block:: console

   $ ros2 launch unknown_key.launch.yaml
   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Caught multiple exceptions when trying to load file of format [yaml]:
    - ValueError: Unexpected key(s) found in `log_info`: {'mesage'}
    - SyntaxError: invalid syntax (unknown_key.launch.yaml, line 1)

An unknown entity type is reported as ``RuntimeError: Unrecognized entity of the type: log_inf``.
YAML syntax errors give the line and column, e.g. ``mapping values are not allowed here in "colon_error.launch.yaml", line 3, column 20``.

Differences with XML
--------------------

The same entities and keys are available in XML and YAML, and substitutions are written the same way.
The differences come from the formats:

- **Children**: in XML they are nested tags; in YAML they are a list, either as the value of the entity or under ``children``.
- **Lists of small entities** (``env``, ``arg``, ``keep``): in XML they are nested tags, e.g. ``<env name="A" value="1"/>``; in YAML they are a list under the key, e.g. ``env: [{name: A, value: "1"}]``.
- **Types**: XML values are always text, converted to the type each key expects, so ``scoped="false"`` and ``value="3"`` both work.
  YAML values keep their YAML type: string keys need quotes around numbers and booleans, and boolean keys such as ``scoped`` need an unquoted ``false``.
- **Entities without keys**: ``<reset_env/>`` in XML, ``reset_env: {}`` in YAML.
- **Comments**: ``<!-- ... -->`` in XML, ``#`` in YAML.
- **Special characters**: XML escapes ``<``, ``&`` and ``"`` as ``&lt;``, ``&amp;`` and ``&quot;``; YAML needs quotes for values with ``: ``, `` #`` or a special first character.
- **Reuse**: YAML has anchors and merge keys; XML has no equivalent.

The `launch_xml documentation <https://docs.ros.org/en/rolling/p/launch_xml/>`__ describes the XML format.
