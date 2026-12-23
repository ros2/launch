^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package launch
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.11.1 (2026-12-23)
-------------------
* Wake LaunchService.run_async when background tasks finish (`#1095 <https://github.com/ros2/launch/issues/1095>`_)
  Since _is_idle() started counting other unfinished tasks on the loop,
  run_async() could stop waiting for good: if such a task was still
  running when shutdown was handled, the service was not idle, and it
  then only waited on its own futures and event queue. Nothing the
  foreign task does reaches those, so when it finished the loop never
  woke up to notice.
  Also wait on the tasks _is_idle() counts, without taking over their
  exceptions, and add a regression test that shuts down while an
  untracked task is still running.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Added Type hints to all functions in actions (`#1094 <https://github.com/ros2/launch/issues/1094>`_)
  * Added Type hints to all functions in actions
  * Added whitespace between , and removed Optional on environment type
  * Fix environment dictionary iteration in launch introspection and launch/actions pytest errors
  * Updated type hints to match suggestions + cast __output to List[Substitution] on failing mypy function
  ---------
* Allow Optional data_type in Entity.get_attr type annotations (`#1093 <https://github.com/ros2/launch/issues/1093>`_)
  Fixes `#888 <https://github.com/ros2/launch/issues/888>`_.
  Reflect that Entity.get_attr() accepts data_type=None (and List[Entity])
  across launch, launch_xml, and launch_yaml, update check_is_list_entity
  and get_data_type_from_identifier in launch.frontend.type_utils, and add
  regression tests for annotations and runtime data_type=None handling.
* Contributors: Chris Lalancette, Clarence Maor Barzilay, Trần Hoài Phú

3.11.0 (2026-12-09)
-------------------
* Fix incorrect wrapped module reference in logging handlers (`#1085 <https://github.com/ros2/launch/issues/1085>`_)
* Remove deprecated string literal period support from TimerAction (`#1081 <https://github.com/ros2/launch/issues/1081>`_)
  Passing a string literal as the `period` of `TimerAction` has been
  deprecated since https://github.com/ros2/launch/pull/462 (Galactic):
  the string was converted to a `float` with a warning. Now it raises a
  `TypeError`, so pass a `float` or a substitution instead. This also
  applies to a quoted number in a YAML launch file, e.g.,
  `period: "1.0"`, which reaches `TimerAction` as a string literal.
* Remove deprecated Parser extension methods (`#1080 <https://github.com/ros2/launch/issues/1080>`_)
  `Parser.is_extension_valid()` and `Parser.get_parser_from_extension()`
  have been deprecated since https://github.com/ros2/launch/pull/516
  (Humble) in favor of `Parser.is_filename_valid()` and
  `Parser.get_parsers_from_filename()`.
* Remove deprecated LaunchConfigurationEquals/NotEquals conditions (`#1079 <https://github.com/ros2/launch/issues/1079>`_)
  `LaunchConfigurationEquals` and `LaunchConfigurationNotEquals` have
  been deprecated since https://github.com/ros2/launch/pull/649 (Iron) in
  favor of `IfCondition` or `UnlessCondition` with the
  `EqualsSubstitution` and `NotEqualsSubstitution` substitutions.
* Fix equals and not-equals substitutions comparing against '' in the frontend (`#1061 <https://github.com/ros2/launch/issues/1061>`_)
  The XML and YAML frontends parse an empty argument, like the '' in
  $(equals $(var test) ''), into an empty list of substitutions.
  EqualsSubstitution.__init_\_ does not treat an empty list as a
  substitution, so it stringifies it to '[]'. As a result an empty value
  compared unequal to '', and the literal value '[]' compared equal to it.
  Pass an empty argument from parse() on as an empty string. This also
  fixes not-equals, which inherits parse().
  Fixes `#1060 <https://github.com/ros2/launch/issues/1060>`_
* Contributors: Christophe Bedard, Dmitry Borovoy, Rahul Seervi

3.10.3 (2026-10-23)
-------------------
* Add boolean launch argument frontend tests (`#1043 <https://github.com/ros2/launch/issues/1043>`_)
* Correct the docstring of DeclareBooleanLaunchArgument (`#1044 <https://github.com/ros2/launch/issues/1044>`_)
* Fix XML examples in DeclareLaunchArgument and DeclareBooleanLaunchArgument docs (`#1037 <https://github.com/ros2/launch/issues/1037>`_)
* Make documentation for XML <arg> default match behavior (`#1032 <https://github.com/ros2/launch/issues/1032>`_)
* Fix launch logging of lazy format arguments (`#1019 <https://github.com/ros2/launch/issues/1019>`_)
* Contributors: Alejandro Hernández Cordero, Jasper van Brakel, Matthew Elwin, Om Vaghasiya, manbujingxindele

3.10.2 (2026-10-01)
-------------------
* Add documentation for signal handling in launch (`#1025 <https://github.com/ros2/launch/issues/1025>`_)
* Fix `#666 <https://github.com/ros2/launch/issues/666>`_ handle SIGTERM (`#712 <https://github.com/ros2/launch/issues/712>`_)
* Describe nested substitutions in conditional expressions (`#1012 <https://github.com/ros2/launch/issues/1012>`_)
* Add OpaqueFunction to the Basic Actions documentation (`#826 <https://github.com/ros2/launch/issues/826>`_) (`#1017 <https://github.com/ros2/launch/issues/1017>`_)
* Make level attribute required on log action and remove log_info.py (`#1024 <https://github.com/ros2/launch/issues/1024>`_)
* Document how the event system works more explicitly (`#1016 <https://github.com/ros2/launch/issues/1016>`_)
* Reject invalid executable boolean attributes (`#1004 <https://github.com/ros2/launch/issues/1004>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1013 <https://github.com/ros2/launch/issues/1013>`_)
* Reject invalid GroupAction boolean attributes (`#1003 <https://github.com/ros2/launch/issues/1003>`_)
* Contributors: Alistair English, Cian Donovan, Michael Carroll, Peace. A, Sunghyun Kwon, William Woodall, Xxy-0905, 渠超胜

3.10.1 (2026-09-02)
-------------------
* Apply launch prefix without overwriting the logger name (`#976 <https://github.com/ros2/launch/issues/976>`_)
* Add string strip substitution (`#997 <https://github.com/ros2/launch/issues/997>`_)
* fix: parse respawn_max_retries YAML strings (`#969 <https://github.com/ros2/launch/issues/969>`_)
* Fix LaunchService._is_idle() to consider active background tasks (`#996 <https://github.com/ros2/launch/issues/996>`_)
* Contributors: Dylan Gallagher, Lidang Jiang, Mosiwon, William Woodall

3.10.0 (2026-05-07)
-------------------
* Robust pytest_ignore_collect for multi-version Pytest compatibility (`#974 <https://github.com/ros2/launch/issues/974>`_)
* Fix Pytest 8/9 compatibility and coroutine leaks in launch_pytest (`#972 <https://github.com/ros2/launch/issues/972>`_)
* Contributors: Michael Carroll

3.9.7 (2026-04-09)
------------------
* Correct typos (`#961 <https://github.com/ros2/launch/issues/961>`_)
* hotfix (`#950 <https://github.com/ros2/launch/issues/950>`_)
* Declare Boolean Launch Argument (`#944 <https://github.com/ros2/launch/issues/944>`_)
* Support frontends for PathJoinSubstitution (`#943 <https://github.com/ros2/launch/issues/943>`_)
* Contributors: Auguste Lalande, Christophe Bedard, David V. Lu!!, Michael Carlstrom

3.9.6 (2026-01-12)
------------------
* test python substitution with submodules (`#688 <https://github.com/ros2/launch/issues/688>`_)
* Scope launch file dir/path locals to included launch file (`#862 <https://github.com/ros2/launch/issues/862>`_)
* Capture the environment variables in TimerAction (`#728 <https://github.com/ros2/launch/issues/728>`_)
* Remove importlib metadata (`#932 <https://github.com/ros2/launch/issues/932>`_)
* Fix intersphinx_mapping format (`#921 <https://github.com/ros2/launch/issues/921>`_)
* Contributors: Christophe Bedard, Jonas Otto, Michael Carlstrom, Sebastian Javier D'Alessandro Szymanowski, Will

3.9.5 (2025-11-07)
------------------
* Make the directory-finding substitutions into a PathSubstitution for / operator (`#914 <https://github.com/ros2/launch//issues/914>`_)
* Expose StringJoinSubstitution to frontend (`#857 <https://github.com/ros2/launch//issues/857>`_)
* Contributors: Christian Ruf, Emerson Knapp

3.9.4 (2025-10-17)
------------------
* Shared logic for substitutions (`#769 <https://github.com/ros2/launch/issues/769>`_)
* Use yaml types (`#781 <https://github.com/ros2/launch/issues/781>`_)
* Switch osrf_pycommon dependency to system package (`#817 <https://github.com/ros2/launch/issues/817>`_)
* Fix all/any in xml and yaml launch files (`#906 <https://github.com/ros2/launch/issues/906>`_)
* Contributors: Matthijs van der Burgh, Michael Carlstrom, Scott K Logan

3.9.3 (2025-10-06)
------------------
* Allow providing launch args to include using let in frontends (`#848 <https://github.com/ros2/launch//issues/848>`_)
* Contributors: Christophe Bedard

3.9.2 (2025-07-29)
------------------
* Fix Setuptoolsdeprecations (`#898 <https://github.com/ros2/launch/issues/898>`_)
* Remove LaunchDescriptionArgument (`#891 <https://github.com/ros2/launch/issues/891>`_)
* Contributors: Harrison Chen, mosfet80

3.9.1 (2025-06-19)
------------------
* Make sure to install py.typed files (`#886 <https://github.com/ros2/launch/issues/886>`_)
* use custom log_file name as per the user setting (`#861 <https://github.com/ros2/launch/issues/861>`_)
* Using ``TimerAction`` with ``SetParameter`` from launch_ros causes crash (`#879 <https://github.com/ros2/launch/issues/879>`_)
* Fix `log\_*` warnings (`#883 <https://github.com/ros2/launch/issues/883>`_)
* Updated `launch` typings (`#831 <https://github.com/ros2/launch/issues/831>`_)
* Allow Path in substitutions, instead of requiring cast to str (`#873 <https://github.com/ros2/launch/issues/873>`_)
* Add a `/` path join operator for `PathJoinSubstitution` (`#868 <https://github.com/ros2/launch/issues/868>`_)
* Other Logging Implementations with `getLevelNamesMapping` fix (`#866 <https://github.com/ros2/launch/issues/866>`_)
* Revert "Add Other Logging Implementations (`#858 <https://github.com/ros2/launch/issues/858>`_)" (`#865 <https://github.com/ros2/launch/issues/865>`_)
  This reverts commit b7b31c45b0eb350deedd282b88398d1ca0d5faf4.
* Add Other Logging Implementations (`#858 <https://github.com/ros2/launch/issues/858>`_)
* Contributors: Christophe Bedard, Emerson Knapp, Kenji Brameld (TRACLabs), Michael Carlstrom, Tanishq Chaudhary

3.9.0 (2025-04-24)
------------------

3.8.1 (2025-04-18)
------------------
* Provide copy of launch configs to TimerAction's entities (`#836 <https://github.com/ros2/launch/issues/836>`_)
* Allow concatenating each path component of PathJoinSubstitution (`#838 <https://github.com/ros2/launch/issues/838>`_)
* Add StringJoinSubstitution substitution (`#843 <https://github.com/ros2/launch/issues/843>`_)
* Add missing test_depend for launch (`#850 <https://github.com/ros2/launch/issues/850>`_)
* Document substitutions concatenation in architecture doc (`#845 <https://github.com/ros2/launch/issues/845>`_)
* Update docs to use proper RST literals (`#837 <https://github.com/ros2/launch/issues/837>`_)
* Fix function params indentation (`#833 <https://github.com/ros2/launch/issues/833>`_)
* Contributors: Christian Ruf, Christophe Bedard, Michael Carlstrom

3.8.0 (2025-02-27)
------------------
* Add ForEach action to repeat entities using iteration-specific values (`#802 <https://github.com/ros2/launch/issues/802>`_)
* Create py.typed (`#828 <https://github.com/ros2/launch/issues/828>`_)
* Improve error reporting by adding file locations to exceptions (`#823 <https://github.com/ros2/launch/issues/823>`_)
* add test coverage for substitution edgecases involving E notation (`#824 <https://github.com/ros2/launch/issues/824>`_)
* Cleanup the launch dependencies. (`#819 <https://github.com/ros2/launch/issues/819>`_)
* Contributors: Chris Lalancette, Christophe Bedard, Michael Carlstrom, Roland Arsenault, danielcranston

3.7.1 (2024-12-20)
------------------
* Fix 'set up' typo (`#813 <https://github.com/ros2/launch/issues/813>`_)
* Contributors: Christophe Bedard

3.7.0 (2024-11-20)
------------------
* Add test_xmllint to all of the ament_python packages. (`#804 <https://github.com/ros2/launch/issues/804>`_)
* Contributors: Chris Lalancette

3.6.1 (2024-07-29)
------------------

3.6.0 (2024-06-25)
------------------

3.5.1 (2024-06-17)
------------------
* Fix typo in comment (`#783 <https://github.com/ros2/launch/issues/783>`_)
* Contributors: Christophe Bedard

3.5.0 (2024-04-26)
------------------

3.4.2 (2024-04-16)
------------------
* (launch) fix describe of PathJoinSubstitution (`#771 <https://github.com/ros2/launch/issues/771>`_)
* Contributors: Matthijs van der Burgh

3.4.1 (2024-03-28)
------------------
* Small fixes for modern flake8. (`#772 <https://github.com/ros2/launch/issues/772>`_)
* Cleanup some type annotations.
* Contributors: Chris Lalancette

3.4.0 (2024-02-07)
------------------
* Rework task exceptions loop. (`#755 <https://github.com/ros2/launch/issues/755>`_)
* add format overriding by environment variables (`#722 <https://github.com/ros2/launch/issues/722>`_)
* Add exception type to error output (`#753 <https://github.com/ros2/launch/issues/753>`_)
* Contributors: Chris Lalancette, David Yackzan, Marc Bestmann

3.3.0 (2024-01-24)
------------------
* Let XML executables/nodes be "required" (like in ROS 1) (`#751 <https://github.com/ros2/launch/issues/751>`_)
* Contributors: Matthew Elwin

3.2.1 (2023-12-26)
------------------

3.2.0 (2023-10-04)
------------------
* Add conditional substitution (`#734 <https://github.com/ros2/launch/issues/734>`_)
* Contributors: Nick Lamprianidis

3.1.0 (2023-09-08)
------------------
* Add maximum times for a process to respawn (`#696 <https://github.com/ros2/launch/issues/696>`_)
* Contributors: Santti4go

3.0.1 (2023-09-07)
------------------
* Add in a timeout for launch pytests. (`#725 <https://github.com/ros2/launch/issues/725>`_)
* Contributors: Chris Lalancette

3.0.0 (2023-08-21)
------------------
* Fix remaining occurrences of "There is no current event loop" (`#723 <https://github.com/ros2/launch/issues/723>`_)
* Update the launch code for newer flake8 and mypy. (`#719 <https://github.com/ros2/launch/issues/719>`_)
* Remove the deprecated some_actions_type.py (`#718 <https://github.com/ros2/launch/issues/718>`_)
* Contributors: Chris Lalancette

2.2.1 (2023-07-11)
------------------
* Improve launch file parsing error messages (`#626 <https://github.com/ros2/launch/issues/626>`_)
* Contributors: Timon Engelke

2.2.0 (2023-06-07)
------------------
* Add file-content launch substitution (`#708 <https://github.com/ros2/launch/issues/708>`_)
* Contributors: Scott K Logan

2.1.0 (2023-04-27)
------------------

2.0.1 (2023-04-12)
------------------
* Document LaunchService.{run,run_async}() return value (`#702 <https://github.com/ros2/launch/issues/702>`_)
* Contributors: Christophe Bedard

2.0.0 (2023-04-11)
------------------
* [rosdoc2] Fix document generation on buildfarm (`#701 <https://github.com/ros2/launch/issues/701>`_)
* Enable document generation using rosdoc2 for ament_python pkgs (`#697 <https://github.com/ros2/launch/issues/697>`_)
* Remove the import of Literal from entity.py. (`#694 <https://github.com/ros2/launch/issues/694>`_)
* Fix flake8 errors. (`#695 <https://github.com/ros2/launch/issues/695>`_)
* add symlink to latest log directory (`#686 <https://github.com/ros2/launch/issues/686>`_)
* Improve type checking (`#679 <https://github.com/ros2/launch/issues/679>`_)
* Contributors: Chris Lalancette, Hervé Audren, Welte, Yadu

1.4.1 (2023-02-24)
------------------
* Fixed typos (`#692 <https://github.com/ros2/launch/issues/692>`_)
* Contributors: Alejandro Hernández Cordero

1.4.0 (2023-02-14)
------------------
* Pass modules to PythonExpression (`#655 <https://github.com/ros2/launch/issues/655>`_)
* Allow ReadyToTest() usage in event handler (`#665 <https://github.com/ros2/launch/issues/665>`_)
* Expose emulate_tty to xml and yaml launch (`#669 <https://github.com/ros2/launch/issues/669>`_)
* Expose sigterm_timeout and sigkill_timeout to xml frontend (`#667 <https://github.com/ros2/launch/issues/667>`_)
* [rolling] Update maintainers - 2022-11-07 (`#671 <https://github.com/ros2/launch/issues/671>`_)
* Contributors: Aditya Pande, Audrow Nash, Blake Anderson, Nikolai Morin

1.3.0 (2022-11-02)
------------------
* Expect deprecation warnings in tests (`#657 <https://github.com/ros2/launch/issues/657>`_)
* Fix the restoring of os.environ to maintain type. (`#656 <https://github.com/ros2/launch/issues/656>`_)
* Implement Any, All, Equals, and NotEquals substitutions (`#649 <https://github.com/ros2/launch/issues/649>`_)
* add LaunchLogDir substitution, replacing log_dir frontend only substitution (`#652 <https://github.com/ros2/launch/issues/652>`_)
* Add special cases to coerce "1" and "0" to bool when using bool coercion only (`#651 <https://github.com/ros2/launch/issues/651>`_)
* Contributors: Chris Lalancette, Jacob Perron, William Woodall, methylDragon

1.2.0 (2022-09-13)
------------------
* Update launch/test/launch/test_execute_local.py
* Added unit test ensuring that output dictionary works with ExecuteLocal
* Addresses issue `#588 <https://github.com/ros2/launch/issues/588>`_, allowing dict for 'output'
* Contributors: Matthew Elwin, Michael Jeronimo

1.1.0 (2022-04-29)
------------------
* Remove unused variables. (`#612 <https://github.com/ros2/launch/issues/612>`_)
* Expose shutdown action to xml frontend (`#611 <https://github.com/ros2/launch/issues/611>`_)
* Contributors: Aditya Pande, Chris Lalancette

1.0.1 (2022-04-13)
------------------
* Sandbox environment in tests to fix repeated job failures (`#609 <https://github.com/ros2/launch/issues/609>`_)
* Contributors: Shane Loretz

1.0.0 (2022-04-12)
------------------

0.23.1 (2022-04-08)
-------------------
* Start Python faster in test_execute_processs_shutdown to avoid flakey failures (`#608 <https://github.com/ros2/launch/issues/608>`_)
* Fix warnings from importlib_metdata on Python 3.10. (`#606 <https://github.com/ros2/launch/issues/606>`_)
* Contributors: Chris Lalancette, Shane Loretz

0.23.0 (2022-03-30)
-------------------
* Add boolean substitutions (`#598 <https://github.com/ros2/launch/issues/598>`_)
* Contributors: Kenji Miyake

0.22.0 (2022-03-28)
-------------------
* Support scoping environment variables (`#601 <https://github.com/ros2/launch/issues/601>`_)
* Fix awaiting shutdown in launch context (`#603 <https://github.com/ros2/launch/issues/603>`_)
* Fix parse respawn var (`#569 <https://github.com/ros2/launch/issues/569>`_)
* Make the logged command pretty in ExecuteLocal (`#594 <https://github.com/ros2/launch/issues/594>`_)
* Contributors: Jacob Perron, Kosuke Takeuchi

0.21.1 (2022-03-01)
-------------------
* 'output' is expanded as a substitution in XML/YAML files (`#577 <https://github.com/ros2/launch/issues/577>`_)
* Skip warning test if warning already happend (`#585 <https://github.com/ros2/launch/issues/585>`_)
* Contributors: Khush Jain, Shane Loretz

0.21.0 (2022-01-14)
-------------------
* Use asyncio.wait with timeout rather than sleep (`#576 <https://github.com/ros2/launch/issues/576>`_)
* Make test_parser compatible with Python older than 3.8 (`#575 <https://github.com/ros2/launch/issues/575>`_)
* Propagate exceptions of completed actions to launch service main loop (`#566 <https://github.com/ros2/launch/issues/566>`_)
* Warn when loading launch extensions fails (`#572 <https://github.com/ros2/launch/issues/572>`_)
* Add in two fixes for Jammy (`#571 <https://github.com/ros2/launch/issues/571>`_)
* Contributors: Chris Lalancette, Scott K Logan, Shane Loretz, tumtom

0.20.0 (2021-11-29)
-------------------
* Evaluate math symbols and functions in python expression (`#557 <https://github.com/ros2/launch/issues/557>`_)
* Document TimerAction params (`#558 <https://github.com/ros2/launch/issues/558>`_)
* Improve launch arguments introspection (`#556 <https://github.com/ros2/launch/issues/556>`_)
* Update maintainers to Aditya Pande and Michel Hidalgo (`#559 <https://github.com/ros2/launch/issues/559>`_)
* Updated maintainers (`#555 <https://github.com/ros2/launch/issues/555>`_)
* First prototype of native pytest plugin for launch based tests (`#528 <https://github.com/ros2/launch/issues/528>`_)
* Allow for raw path specification in IncludeLaunchDescription (`#544 <https://github.com/ros2/launch/issues/544>`_)
* Adding Executable description class (`#454 <https://github.com/ros2/launch/issues/454>`_)
* event handlers: Allow to match the target action with a callable and not only with an object instance (`#540 <https://github.com/ros2/launch/issues/540>`_)
* Add AppendEnvironmentVariable action (`#543 <https://github.com/ros2/launch/issues/543>`_)
* Document EnvironmentVariable substitution resolution context caveat (`#541 <https://github.com/ros2/launch/issues/541>`_)
* Feature clear launch configs (`#515 <https://github.com/ros2/launch/issues/515>`_)
* Add examples to ExecuteProcess docs (`#525 <https://github.com/ros2/launch/issues/525>`_)
* Fix `DeclareLaunchArgument` xml parsing and constructor (`#529 <https://github.com/ros2/launch/issues/529>`_)
* Fix pytest run on Windows (`#526 <https://github.com/ros2/launch/issues/526>`_)
* Improving docs (`#523 <https://github.com/ros2/launch/issues/523>`_)
* Add filtering mechanism for executable prefix application (`#522 <https://github.com/ros2/launch/issues/522>`_)
* Contributors: Aditya Pande, Audrow Nash, Cameron Miller, Christophe Bedard, David V. Lu!!, Derek Chopp, Immanuel Martini, Ivan Santiago Paunovic, roger-strain

0.19.0 (2021-07-15)
-------------------
* Make each parser extension provide a set of file extensions (`#516 <https://github.com/ros2/launch/issues/516>`_)
* Contributors: Christophe Bedard

0.18.0 (2021-06-18)
-------------------
* Add missing exec dependency on PyYAML (`#493 <https://github.com/ros2/launch/issues/493>`_)
* Refactor TimerAction to allow RosTimer to extend (`#512 <https://github.com/ros2/launch/issues/512>`_)
* Improve (Not)Equals condition type hinting (`#510 <https://github.com/ros2/launch/issues/510>`_)
* Contributors: HMellor, Rebecca Butler, Scott K Logan

0.17.0 (2021-04-06)
-------------------
* Only try to wrap the fd in a socket on Windows (`#498 <https://github.com/ros2/launch/issues/498>`_)
* Close the socket pair used for signal management (`#497 <https://github.com/ros2/launch/issues/497>`_)
* Remove is_winsock_handle() and instead test if wrapping the handle in a socket.socket() works (`#494 <https://github.com/ros2/launch/issues/494>`_)
* Add frontend substitution for logging directory (`#490 <https://github.com/ros2/launch/issues/490>`_)
* Contributors: Ivan Santiago Paunovic, Jacob Perron

0.16.0 (2021-03-19)
-------------------
* Add arg_choice arg to DeclareLaunchArguments (`#483 <https://github.com/ros2/launch/issues/483>`_)
* Contributors: Victor Lopez

0.15.0 (2021-01-25)
-------------------
* Support Python 3.8-provided importlib.metadata (`#482 <https://github.com/ros2/launch/issues/482>`_)
* Workaround asyncio signal handling on Unix (`#479 <https://github.com/ros2/launch/issues/479>`_)
* Handle signals within the asyncio loop. (`#476 <https://github.com/ros2/launch/issues/476>`_)
* Support non-interactive launch.LaunchService runs (`#475 <https://github.com/ros2/launch/issues/475>`_)
* Contributors: Michel Hidalgo, Scott K Logan

0.14.0 (2020-12-08)
-------------------
* print stderr message when command failed (`#474 <https://github.com/ros2/launch/issues/474>`_)
* Add frontend support for LogInfo action (`#467 <https://github.com/ros2/launch/issues/467>`_)
* Contributors: Jacob Perron, Takamasa Horibe

0.13.0 (2020-11-04)
-------------------
* Validate unparsed attributes and subentities in launch_xml and launch_yaml (`#468 <https://github.com/ros2/launch/issues/468>`_)
* Fix bug in launch.actions.TimerAction.parse() (`#470 <https://github.com/ros2/launch/issues/470>`_)
* Allow configuring logging directory through environment variables (`#460 <https://github.com/ros2/launch/issues/460>`_)
* Update package maintainers (`#465 <https://github.com/ros2/launch/issues/465>`_)
* Expose Timer action in launch xml (`#462 <https://github.com/ros2/launch/issues/462>`_)
* Fix dollar symbols in substitution grammar (`#461 <https://github.com/ros2/launch/issues/461>`_)
* Contributors: Christophe Bedard, Ivan Santiago Paunovic, Michel Hidalgo

0.12.0 (2020-08-18)
-------------------
* Add new conditions for checking launch configuration values (`#453 <https://github.com/ros2/launch/issues/453>`_)
* Contributors: Jacob Perron

0.11.1 (2020-08-14)
-------------------
* Refactor launch service run_async loop to wait on futures and queued events (`#449 <https://github.com/ros2/launch/issues/449>`_)
* Fix documentation typo (`#446 <https://github.com/ros2/launch/issues/446>`_)
* Fix type_utils.extract_type() function. (`#445 <https://github.com/ros2/launch/issues/445>`_)
* Contributors: Jacob Perron, Michel Hidalgo

0.11.0 (2020-08-04)
-------------------
* Handle empty strings in type coercion. (`#443 <https://github.com/ros2/launch/issues/443>`_)
* Consolidate type_utils in a way that can be reused in substitution results that need to be coerced to a specific type (`#438 <https://github.com/ros2/launch/issues/438>`_)
* Delete unnecessary loading of 'launch.frontend.interpolate_substitution_method' entry point that was never used (`#434 <https://github.com/ros2/launch/issues/434>`_)
* Avoid side effect, defer until needed (`#432 <https://github.com/ros2/launch/issues/432>`_)
* Remove pkg_resources, replace it with the use of the more modern importlib* libraries. (`#430 <https://github.com/ros2/launch/issues/430>`_)
* Remove the asyncio.wait loop parameter. (`#429 <https://github.com/ros2/launch/issues/429>`_)
* Add pytest.ini so local tests don't display warning (`#428 <https://github.com/ros2/launch/issues/428>`_)
* Defer shutdown if already running (`#427 <https://github.com/ros2/launch/issues/427>`_)
* Add respawn and respawn_delay support (`#426 <https://github.com/ros2/launch/issues/426>`_)
* Fix up parser.py (`#414 <https://github.com/ros2/launch/issues/414>`_)
* Contributors: CHEN, Chris Lalancette, Dan Rose, Dirk Thomas, Ivan Santiago Paunovic, Jorge Perez, Michel Hidalgo

0.10.2 (2020-05-26)
-------------------
* Fix new flake8 errors. (`#420 <https://github.com/ros2/launch/issues/420>`_)
* Contributors: Michel Hidalgo

0.10.1 (2020-05-08)
-------------------
* removed deprecated loop parameter call (`#387 <https://github.com/ros2/launch/issues/387>`_) (`#410 <https://github.com/ros2/launch/issues/410>`_)
* Contributors: Zahi Kakish

0.10.0 (2020-04-24)
-------------------
* remove Python 3.5 specific logic (`#401 <https://github.com/ros2/launch/issues/401>`_)
* use typing.TYPE_CHECKING to avoid flake8 failure (`#398 <https://github.com/ros2/launch/issues/398>`_)
* Suppress flake8 A003 warning (`#395 <https://github.com/ros2/launch/issues/395>`_)
* more verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Remove unnecessary overloads (`#389 <https://github.com/ros2/launch/issues/389>`_)
* Simplify type annotation (`#388 <https://github.com/ros2/launch/issues/388>`_)
* Add support for anon substitution (`#384 <https://github.com/ros2/launch/issues/384>`_)
* Make RegisterEventHandler describe its sub-entities (`#386 <https://github.com/ros2/launch/issues/386>`_)
* Fix parsing of cmd line arguments in XML and yaml file (`#379 <https://github.com/ros2/launch/issues/379>`_)
* Only allow ExecuteProcess actions to execute once (`#375 <https://github.com/ros2/launch/issues/375>`_)
* Fix grammar in docstring (`#373 <https://github.com/ros2/launch/issues/373>`_)
* Release loop lock before waiting for it to do work (`#369 <https://github.com/ros2/launch/issues/369>`_)
* Adds `Command` substitution (`#367 <https://github.com/ros2/launch/issues/367>`_)
* Handle case where output buffer is closed during shutdown (`#365 <https://github.com/ros2/launch/issues/365>`_)
* Use imperative mood in docstrings. (`#362 <https://github.com/ros2/launch/issues/362>`_)
* Contributors: Dirk Thomas, Ivan Santiago Paunovic, Jacob Perron, Jorge Perez, Peter Baughman, Shane Loretz, Steven! Ragnarök, William Woodall

0.9.5 (2019-11-13)
------------------
* fix PendingDeprecationWarning about asyncio.Task.current_task (`#355 <https://github.com/ros2/launch/issues/355>`_)
* import collections.abc (`#354 <https://github.com/ros2/launch/issues/354>`_)
* Contributors: Dirk Thomas

0.9.4 (2019-11-08)
------------------
* Fix ExecuteProcess.get_sub_entities() implementation. (`#353 <https://github.com/ros2/launch/issues/353>`_)
* Contributors: Michel Hidalgo

0.9.3 (2019-10-23)
------------------

0.9.2 (2019-10-23)
------------------

0.9.1 (2019-09-25)
------------------
* Fix error in ExecuteProcess parse classmethod (`#339 <https://github.com/ros2/launch/issues/339>`_)
* Add support to ignore fields when parsing ExecuteProcess. (`#336 <https://github.com/ros2/launch/issues/336>`_)
* Make parse_substitution handle zero-width text. (`#335 <https://github.com/ros2/launch/issues/335>`_)
* Fix InvalidLaunchFileError error message. (`#333 <https://github.com/ros2/launch/issues/333>`_)
* Fix default Action describe_conditional_sub_entities() implementation. (`#334 <https://github.com/ros2/launch/issues/334>`_)
* Contributors: Michel Hidalgo, ivanpauno

0.9.0 (2019-09-18)
------------------
* Fix "'GroupAction' object has no attribute 'actions'" error (`#327 <https://github.com/ros2/launch/issues/327>`_)
* install package marker and manifest (`#323 <https://github.com/ros2/launch/issues/323>`_)
* Make IncludeLaunchDescription force launch_arguments (`#284 <https://github.com/ros2/launch/issues/284>`_)
* fix expectation for test on Windows (`#319 <https://github.com/ros2/launch/issues/319>`_)
* Improve error message when a failing to include launch file (`#315 <https://github.com/ros2/launch/issues/315>`_)
* Fix launch argument listing/checking issues (`#310 <https://github.com/ros2/launch/issues/310>`_)
* Support LaunchService injection into pre-shutdown tests. (`#308 <https://github.com/ros2/launch/issues/308>`_)
* Fix test_expose_decorators failures (`#307 <https://github.com/ros2/launch/issues/307>`_)
* Add assertWaitForStartup method to match assertWaitForShutdown (`#278 <https://github.com/ros2/launch/issues/278>`_)
* Add support for conditions in IncludeLaunchDescription actions (`#304 <https://github.com/ros2/launch/issues/304>`_)
* Convert list comprehension to generator (`#300 <https://github.com/ros2/launch/issues/300>`_)
* Don't create a log directory every time the launch logger is imported. (`#299 <https://github.com/ros2/launch/issues/299>`_)
* Avoid registering atexit on windows (`#297 <https://github.com/ros2/launch/issues/297>`_)
* Correct launch service sigterm handling (`#294 <https://github.com/ros2/launch/issues/294>`_)
* fix encoding handling when writing to stdout and log files (`#280 <https://github.com/ros2/launch/issues/280>`_)
* More idiomatic typecheck-only imports (`#285 <https://github.com/ros2/launch/issues/285>`_)
* Add deprecated argument to LaunchDescriptionn (`#291 <https://github.com/ros2/launch/issues/291>`_)
* Add support for not optional environment variable substitution (`#288 <https://github.com/ros2/launch/issues/288>`_)
* Add parsing method to PythonExpression substitution (`#281 <https://github.com/ros2/launch/issues/281>`_)
* Revert "Revert "[execute_process] emulate_tty configurable and defaults to true"" (`#277 <https://github.com/ros2/launch/issues/277>`_)
* Refactor `launch.frontend` file loading (`#271 <https://github.com/ros2/launch/issues/271>`_)
* Revert "[execute_process] emulate_tty configurable and defaults to true (`#265 <https://github.com/ros2/launch/issues/265>`_)" (`#276 <https://github.com/ros2/launch/issues/276>`_)
* fix linter warnings (`#274 <https://github.com/ros2/launch/issues/274>`_)
* [execute_process] emulate_tty configurable and defaults to true (`#265 <https://github.com/ros2/launch/issues/265>`_)
* Add parsing method for dirname substitution (`#273 <https://github.com/ros2/launch/issues/273>`_)
* Add parsing methods for SetEnviromentVariable and UnsetEnviromentVariable (`#272 <https://github.com/ros2/launch/issues/272>`_)
* Add parsing method for `DeclareLaunchArgument` (`#270 <https://github.com/ros2/launch/issues/270>`_)
* Add frontend module in launch, launch_xml and launch_yaml packages (`#226 <https://github.com/ros2/launch/issues/226>`_)
* Add PathJoinSubstitution (`#266 <https://github.com/ros2/launch/issues/266>`_)
* Fix EventHandler type hints (`#264 <https://github.com/ros2/launch/issues/264>`_)
* Fix build_cop `#214 <https://github.com/ros2/launch/issues/214>`_ (`#259 <https://github.com/ros2/launch/issues/259>`_)
* Fix get_launch_arguments to not crash on conditional sub entities (`#257 <https://github.com/ros2/launch/issues/257>`_)
* Use stderr logger instead of buffer (`#258 <https://github.com/ros2/launch/issues/258>`_)
* Line buffering of logger output (`#255 <https://github.com/ros2/launch/issues/255>`_)
* Contributors: Chris Lalancette, Dan Rose, Daniel Stonier, Dirk Thomas, Jacob Perron, Michel Hidalgo, Peter Baughman, Scott K Logan, William Woodall, ivanpauno

0.8.3 (2019-05-29)
------------------
* Changed IncludeLaunchDescription to not check declared arguments of subentities in order to work around an issue preventing nested arugments until a better fix can be done. (`#249 <https://github.com/ros2/launch/issues/249>`_)
* Fixed a bug where logging messages could be duplicated and improved logging's apperance on the CLI. (`#250 <https://github.com/ros2/launch/issues/250>`_)
* Contributors: Michel Hidalgo, ivanpauno

0.8.2 (2019-05-20)
------------------
* Moved some common code to LaunchDescriptionSource (`#234 <https://github.com/ros2/launch/issues/234>`_)
* Please flake8 on launch package. (`#241 <https://github.com/ros2/launch/issues/241>`_)
* Allow substitution in variable_name of LaunchConfiguration substitutions (`#235 <https://github.com/ros2/launch/issues/235>`_)
* Add support for custom launch log file handling (`#233 <https://github.com/ros2/launch/issues/233>`_)
* Contributors: Michel Hidalgo, ivanpauno

0.8.1 (2019-05-08)
------------------

0.8.0 (2019-04-13)
------------------
* Added SetEnvironmentVariable and UnsetEnvironmentVariable actions `#164 <https://github.com/ros2/launch/issues/164>`_ (`#216 <https://github.com/ros2/launch/issues/216>`_)
* Used one sentence per line in docs. (`#219 <https://github.com/ros2/launch/issues/219>`_)
* Added support for external ExecuteProcess output overrides. (`#218 <https://github.com/ros2/launch/issues/218>`_)
* Logged the launch logging config before running. (`#217 <https://github.com/ros2/launch/issues/217>`_)
* Fixed treating stderr output separate from stdout. (`#212 <https://github.com/ros2/launch/issues/212>`_)
* Replaced characters with marker when there is a decoding error. (`#202 <https://github.com/ros2/launch/issues/202>`_)
* Added LaunchLogger class. (`#145 <https://github.com/ros2/launch/issues/145>`_)
* Added test actions. (`#178 <https://github.com/ros2/launch/issues/178>`_)
* Fixed to close subprocess transport on execute action cleanup. (`#198 <https://github.com/ros2/launch/issues/198>`_)
* Updated logger.warn (deprecated) to logger.warning. (`#199 <https://github.com/ros2/launch/issues/199>`_)
* Dropped legacy launch package. (`#191 <https://github.com/ros2/launch/issues/191>`_)
* Migrated legacy launch API tests. (`#167 <https://github.com/ros2/launch/issues/167>`_)
* Updated to cancel Timers on shutdown. (`#181 <https://github.com/ros2/launch/issues/181>`_)
* Fixed timer global init of event handler. (`#184 <https://github.com/ros2/launch/issues/184>`_)
* Added support for required nodes (`#179 <https://github.com/ros2/launch/issues/179>`_)
* Updated to ensure event handlers add event to context locals. (`#177 <https://github.com/ros2/launch/issues/177>`_)
* Added OnProcessStart event handler. (`#171 <https://github.com/ros2/launch/issues/171>`_)
* Corrected OnProcessExit typing for Callable. (`#170 <https://github.com/ros2/launch/issues/170>`_)
* Removed whitespace in keyword arg. (`#169 <https://github.com/ros2/launch/issues/169>`_)
* Contributors: Dirk Thomas, Jacob Perron, Kyle Fazzari, Michel Hidalgo, Peter Baughman, Shane Loretz, William Woodall, ivanpauno, oswinso

0.7.3 (2018-12-13)
------------------
* Fixed deprecation warning related to collections.abc (`#158 <https://github.com/ros2/launch/pull/158>`_)
* Contributors: William Woodall

0.7.2 (2018-12-06)
------------------
* Changed the signit handler os it executes the shutdown event synchronously (`#156 <https://github.com/ros2/launch/issues/156>`_)
* Contributors: Jonathan Chapple, Steven! Ragnarök, William Woodall

0.7.1 (2018-11-16)
------------------
* Fixed setup.py versions (`#155 <https://github.com/ros2/launch/issues/155>`_)
* Contributors: Steven! Ragnarök

0.7.0 (2018-11-16)
------------------
* Fixed a bug to ensure that shutdown event is handled correctly (`#154 <https://github.com/ros2/launch/issues/154>`_)
  * There was a potential race condition in between when the shutdown event is emitted and the rest of the shutdown handling code.
  * This introduces an additional await to ensure that the event is emitted before proceeding.
* Fixed example to always use shell to avoid inconsistency of time being a shell command or executable (`#150 <https://github.com/ros2/launch/issues/150>`_)
* Added tests for class_tools module and fix is_a_subclass() (`#142 <https://github.com/ros2/launch/issues/142>`_)
* Added tests for the utilities module (`#143 <https://github.com/ros2/launch/issues/143>`_)
* Added 'handle_once' property for unregistering an EventHandler after one event (`#141 <https://github.com/ros2/launch/issues/141>`_)
* Added UnregisterEventHandler action (`#110 <https://github.com/ros2/launch/issues/110>`_)
* Changed LaunchService so that it returns ``1`` on caught exceptions from within launch (`#136 <https://github.com/ros2/launch/issues/136>`_)
* Added ability to define and pass launch arguments to launch files (`#123 <https://github.com/ros2/launch/issues/123>`_)
  * Added self descriptions for substitutions
  * Added tracebacks back to the output by default
  * Added new actions for declaring launch arguments
  * Added new method on LaunchDescription which gets all declared arguments within
  * Added ability to pass arguments when including a launch description
  * Added description for local variables used in Node action
  * Added ability to show and pass launch arguments on the command line
  * Added an accessor for the Condition of an Action
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Added UnsetLaunchConfiguration action and tests (`#134 <https://github.com/ros2/launch/issues/134>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Added GroupAction for conditionally including other actions and scoping (`#133 <https://github.com/ros2/launch/issues/133>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Added optional name argument to ExecuteProcess (`#129 <https://github.com/ros2/launch/issues/129>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Added a new pair of actions for pushing and popping launch configurations (`#128 <https://github.com/ros2/launch/issues/128>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Contributors: Dirk Thomas, Jacob Perron, Michael Carroll, William Woodall, dhood

0.6.0 (2018-08-20)
------------------
* Added a way to include other Python launch files (`#122 <https://github.com/ros2/launch/issues/122>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Implemented the concept of Action conditions (`#121 <https://github.com/ros2/launch/issues/121>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Added IncludeLaunchDescription action (`#120 <https://github.com/ros2/launch/issues/120>`_)
  * fixes `#115 <https://github.com/ros2/launch/issues/115>`_
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Contributors: William Woodall

0.5.2 (2018-07-17)
------------------
* Made a change to avoid reentrancy of signal handlers (`#99 <https://github.com/ros2/launch/issues/99>`_)
* Ignored warning for builtins A003 (`#100 <https://github.com/ros2/launch/issues/100>`_)
* Fixed exception when launch process with environment variables (`#96 <https://github.com/ros2/launch/issues/96>`_)
* Contributors: Shane Loretz, William Woodall, dhood

0.5.1 (2018-06-27)
------------------
* Changed the behavior when signaling SIGINT to subprocesses on Windows, where it now does SIGTERM instead, because SIGINT causes a ValueError about SIGINT being an unsupported signal number. (`#94 <https://github.com/ros2/launch/issues/94>`_)
* Fixed a bug by avoiding reentrancy in the SIGINT signal handler. (`#92 <https://github.com/ros2/launch/issues/92>`_)
* Various Windows fixes. (`#87 <https://github.com/ros2/launch/issues/87>`_)
  * LaunchService.run() now returns non-0 when there are exceptions in coroutines.
  * Updated ``launch_counters.py`` example for Windows.
  * Fixed a bug that would cause mismatched asyncio loops in some futures.
  * Addressed the fact that ``signal.SIGKILL`` doesn’t exist on Windows, so emulate it in our Event.
  * Fixed an issue that resulted in spurious asyncio errors in LaunchService test.
* Contributors: William Woodall, dhood

0.5.0 (2018-06-19)
------------------
* Fixed a bug where unclosed asyncio loops caused a traceback on the terminal on exit, but only in Python 3.5 (`#85 <https://github.com/ros2/launch/issues/85>`_)
* Changed to use variable typing in comments to support python 3.5 (`#81 <https://github.com/ros2/launch/issues/81>`_)
* New launch API (`#74 <https://github.com/ros2/launch/issues/74>`_)
  * See pull request for more details and links to architecture documentation and the design doc.
* Moved launch source files into launch.legacy namespace (`#73 <https://github.com/ros2/launch/issues/73>`_)
  * This was in preparation for the new launch API.
* [for launch.legacy] fixed a flake8 warning (`#72 <https://github.com/ros2/launch/issues/72>`_)
* [for launch.legacy] set zip_safe to avoid warning during installation (`#71 <https://github.com/ros2/launch/issues/71>`_)
* [for launch.legacy] Fix hang on keyboard interrupt (`#69 <https://github.com/ros2/launch/issues/69>`_)
  * When keyboard interrupt exception occurs loop.run_forever is called. But there is no loop.stop call. This causes a hang.
* Contributors: Devin, Dirk Thomas, William Woodall, dhood
