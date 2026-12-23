^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package launch_xml
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.11.1 (2026-12-23)
-------------------
* Allow Optional data_type in Entity.get_attr type annotations (`#1093 <https://github.com/ros2/launch/issues/1093>`_)
  Fixes `#888 <https://github.com/ros2/launch/issues/888>`_.
  Reflect that Entity.get_attr() accepts data_type=None (and List[Entity])
  across launch, launch_xml, and launch_yaml, update check_is_list_entity
  and get_data_type_from_identifier in launch.frontend.type_utils, and add
  regression tests for annotations and runtime data_type=None handling.
* Contributors: Trần Hoài Phú

3.11.0 (2026-12-09)
-------------------
* Fix equals and not-equals substitutions comparing against '' in the frontend (`#1061 <https://github.com/ros2/launch/issues/1061>`_)
  The XML and YAML frontends parse an empty argument, like the '' in
  $(equals $(var test) ''), into an empty list of substitutions.
  EqualsSubstitution.__init_\_ does not treat an empty list as a
  substitution, so it stringifies it to '[]'. As a result an empty value
  compared unequal to '', and the literal value '[]' compared equal to it.
  Pass an empty argument from parse() on as an empty string. This also
  fixes not-equals, which inherits parse().
  Fixes `#1060 <https://github.com/ros2/launch/issues/1060>`_
* Contributors: Rahul Seervi

3.10.3 (2026-10-23)
-------------------
* Add boolean launch argument frontend tests (`#1043 <https://github.com/ros2/launch/issues/1043>`_)
* Contributors: Om Vaghasiya

3.10.2 (2026-10-01)
-------------------
* Make level attribute required on log action and remove log_info.py (`#1024 <https://github.com/ros2/launch/issues/1024>`_)
* Reject invalid executable boolean attributes (`#1004 <https://github.com/ros2/launch/issues/1004>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1013 <https://github.com/ros2/launch/issues/1013>`_)
* Reject invalid GroupAction boolean attributes (`#1003 <https://github.com/ros2/launch/issues/1003>`_)
* Sandbox environment variables in launch_xml/launch_yaml tests (`#1001 <https://github.com/ros2/launch/issues/1001>`_)
* Contributors: Michael Carroll, Peace. A, 渠超胜

3.10.1 (2026-09-02)
-------------------
* Add string strip substitution (`#997 <https://github.com/ros2/launch/issues/997>`_)
* Contributors: Dylan Gallagher

3.10.0 (2026-05-07)
-------------------

3.9.7 (2026-04-09)
------------------
* Correct typos (`#961 <https://github.com/ros2/launch/issues/961>`_)
* Support frontends for PathJoinSubstitution (`#943 <https://github.com/ros2/launch/issues/943>`_)
* Contributors: Auguste Lalande, Christophe Bedard

3.9.6 (2026-01-12)
------------------
* Capture the environment variables in TimerAction (`#728 <https://github.com/ros2/launch/issues/728>`_)
* Contributors: Sebastian Javier D'Alessandro Szymanowski

3.9.5 (2025-11-07)
------------------
* Expose StringJoinSubstitution to frontend (`#857 <https://github.com/ros2/launch//issues/857>`_)
* Contributors: Christian Ruf

3.9.4 (2025-10-17)
------------------
* Fix all/any in xml and yaml launch files (`#906 <https://github.com/ros2/launch/issues/906>`_)
* Contributors: Matthijs van der Burgh

3.9.3 (2025-10-06)
------------------
* Allow providing launch args to include using let in frontends (`#848 <https://github.com/ros2/launch//issues/848>`_)
* Contributors: Christophe Bedard

3.9.2 (2025-07-29)
------------------
* Fix Setuptoolsdeprecations (`#898 <https://github.com/ros2/launch/issues/898>`_)
* Contributors: mosfet80

3.9.1 (2025-06-19)
------------------
* Make sure to install py.typed files (`#886 <https://github.com/ros2/launch/issues/886>`_)
* Add remaining `py.typed` (`#884 <https://github.com/ros2/launch/issues/884>`_)
* Fix `log\_*` warnings (`#883 <https://github.com/ros2/launch/issues/883>`_)
* Allow Path in substitutions, instead of requiring cast to str (`#873 <https://github.com/ros2/launch/issues/873>`_)
* Other Logging Implementations with `getLevelNamesMapping` fix (`#866 <https://github.com/ros2/launch/issues/866>`_)
* Revert "Add Other Logging Implementations (`#858 <https://github.com/ros2/launch/issues/858>`_)" (`#865 <https://github.com/ros2/launch/issues/865>`_)
  This reverts commit b7b31c45b0eb350deedd282b88398d1ca0d5faf4.
* Add Other Logging Implementations (`#858 <https://github.com/ros2/launch/issues/858>`_)
* Contributors: Christophe Bedard, Emerson Knapp, Michael Carlstrom

3.9.0 (2025-04-24)
------------------

3.8.1 (2025-04-18)
------------------

3.8.0 (2025-02-27)
------------------
* Add ForEach action to repeat entities using iteration-specific values (`#802 <https://github.com/ros2/launch/issues/802>`_)
* Stop loading extensions during launch\_{xml,yaml} tests. (`#820 <https://github.com/ros2/launch/issues/820>`_)
* Cleanup the launch dependencies. (`#819 <https://github.com/ros2/launch/issues/819>`_)
* Contributors: Chris Lalancette, Christophe Bedard

3.7.1 (2024-12-20)
------------------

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

3.5.0 (2024-04-26)
------------------

3.4.2 (2024-04-16)
------------------

3.4.1 (2024-03-28)
------------------
* launch_xml: fix xml syntax in README (`#770 <https://github.com/ros2/launch/issues/770>`_)
* Contributors: Steve Peters

3.4.0 (2024-02-07)
------------------

3.3.0 (2024-01-24)
------------------
* Let XML executables/nodes be "required" (like in ROS 1) (`#751 <https://github.com/ros2/launch/issues/751>`_)
  * Let XML nodes be "required"
  Essentially on_exit="shutdown" is equivalent to ROS 1 required="true".
  This feature is implemented using the python launchfile on_exit mechanism.
  Right now "shutdown" is the only action accepted by on_exit,
  but theoretically more "on_exit" actions could be added later.
  Example:
  <executable cmd="ls" on_exit="shutdown"/>
  * Added tests for yaml
* Contributors: Matthew Elwin

3.2.1 (2023-12-26)
------------------

3.2.0 (2023-10-04)
------------------

3.1.0 (2023-09-08)
------------------

3.0.1 (2023-09-07)
------------------

3.0.0 (2023-08-21)
------------------

2.2.1 (2023-07-11)
------------------
* Improve launch file parsing error messages (`#626 <https://github.com/ros2/launch/issues/626>`_)
* Contributors: Timon Engelke

2.2.0 (2023-06-07)
------------------

2.1.0 (2023-04-27)
------------------

2.0.1 (2023-04-12)
------------------

2.0.0 (2023-04-11)
------------------

1.4.1 (2023-02-24)
------------------
* Fixed typos (`#692 <https://github.com/ros2/launch/issues/692>`_)
* Contributors: Alejandro Hernández Cordero

1.4.0 (2023-02-14)
------------------
* Expose emulate_tty to xml and yaml launch (`#669 <https://github.com/ros2/launch/issues/669>`_)
* Expose sigterm_timeout and sigkill_timeout to xml frontend (`#667 <https://github.com/ros2/launch/issues/667>`_)
* [rolling] Update maintainers - 2022-11-07 (`#671 <https://github.com/ros2/launch/issues/671>`_)
* Contributors: Aditya Pande, Audrow Nash

1.3.0 (2022-11-02)
------------------

1.2.0 (2022-09-13)
------------------

1.1.0 (2022-04-29)
------------------

1.0.1 (2022-04-13)
------------------

1.0.0 (2022-04-12)
------------------

0.23.1 (2022-04-08)
-------------------
* Fix sphinx directive to cross-ref Launch method (`#605 <https://github.com/ros2/launch/issues/605>`_)
* Contributors: Abrar Rahman Protyasha

0.23.0 (2022-03-30)
-------------------
* Add boolean substitutions (`#598 <https://github.com/ros2/launch/issues/598>`_)
* Contributors: Kenji Miyake

0.22.0 (2022-03-28)
-------------------
* Support scoping environment variables (`#601 <https://github.com/ros2/launch/issues/601>`_)
* Contributors: Jacob Perron

0.21.1 (2022-03-01)
-------------------
* 'output' is expanded as a substitution in XML/YAML files (`#577 <https://github.com/ros2/launch/issues/577>`_)
* Contributors: Khush Jain

0.21.0 (2022-01-14)
-------------------

0.20.0 (2021-11-29)
-------------------
* Declare frontend group dependency & use explicit dependencies in launch_testing (`#520 <https://github.com/ros2/launch/issues/520>`_)
* Update maintainers to Aditya Pande and Michel Hidalgo (`#559 <https://github.com/ros2/launch/issues/559>`_)
* Updated maintainers (`#555 <https://github.com/ros2/launch/issues/555>`_)
* Add AppendEnvironmentVariable action (`#543 <https://github.com/ros2/launch/issues/543>`_)
* Feature clear launch configs (`#515 <https://github.com/ros2/launch/issues/515>`_)
* Fix `DeclareLaunchArgument` xml parsing and constructor (`#529 <https://github.com/ros2/launch/issues/529>`_)
* Add 'launch' to sets of launch file extensions (`#518 <https://github.com/ros2/launch/issues/518>`_)
* Contributors: Aditya Pande, Audrow Nash, Christophe Bedard, Derek Chopp, Ivan Santiago Paunovic

0.19.0 (2021-07-15)
-------------------
* Make each parser extension provide a set of file extensions (`#516 <https://github.com/ros2/launch/issues/516>`_)
* Contributors: Christophe Bedard

0.18.0 (2021-06-18)
-------------------

0.17.0 (2021-04-06)
-------------------

0.16.0 (2021-03-19)
-------------------

0.15.0 (2021-01-25)
-------------------

0.14.0 (2020-12-08)
-------------------
* Add frontend support for LogInfo action (`#467 <https://github.com/ros2/launch/issues/467>`_)
* Contributors: Jacob Perron

0.13.0 (2020-11-04)
-------------------
* Validate unparsed attributes and subentities in launch_xml and launch_yaml (`#468 <https://github.com/ros2/launch/issues/468>`_)
* Add test for launch.actions.TimerAction (`#470 <https://github.com/ros2/launch/issues/470>`_)
* Update package maintainers (`#465 <https://github.com/ros2/launch/issues/465>`_)
* Contributors: Ivan Santiago Paunovic, Michel Hidalgo

0.12.0 (2020-08-18)
-------------------

0.11.1 (2020-08-14)
-------------------

0.11.0 (2020-08-04)
-------------------
* Use new type_utils functions (`#438 <https://github.com/ros2/launch/issues/438>`_)
* Add pytest.ini so local tests don't display warning (`#428 <https://github.com/ros2/launch/issues/428>`_)
* Contributors: Chris Lalancette, Ivan Santiago Paunovic

0.10.2 (2020-05-26)
-------------------

0.10.1 (2020-05-08)
-------------------

0.10.0 (2020-04-24)
-------------------
* more verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Use imperative mood in docstrings. (`#362 <https://github.com/ros2/launch/issues/362>`_)
* Contributors: Dirk Thomas, Steven! Ragnarök

0.9.5 (2019-11-13)
------------------

0.9.4 (2019-11-08)
------------------

0.9.3 (2019-10-23)
------------------

0.9.2 (2019-10-23)
------------------
* install resource marker file for packages (`#341 <https://github.com/ros2/launch/issues/341>`_)
* Contributors: Dirk Thomas

0.9.1 (2019-09-25)
------------------

0.9.0 (2019-09-18)
------------------
* install package manifest (`#330 <https://github.com/ros2/launch/issues/330>`_)
* Add deprecated argument to LaunchDescriptionn (`#291 <https://github.com/ros2/launch/issues/291>`_)
* Add support for not optional environment variable substitution (`#288 <https://github.com/ros2/launch/issues/288>`_)
* Add parsing methods for SetEnviromentVariable and UnsetEnviromentVariable (`#272 <https://github.com/ros2/launch/issues/272>`_)
* Add parsing method for `DeclareLaunchArgument` (`#270 <https://github.com/ros2/launch/issues/270>`_)
* Add frontend module in launch, launch_xml and launch_yaml packages (`#226 <https://github.com/ros2/launch/issues/226>`_)
* Contributors: Dirk Thomas, ivanpauno
