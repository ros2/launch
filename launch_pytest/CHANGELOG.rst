^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package launch_pytest
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.11.1 (2026-12-23)
-------------------

3.11.0 (2026-12-09)
-------------------

3.10.3 (2026-10-23)
-------------------

3.10.2 (2026-10-01)
-------------------
* Remove unused launch_pytest talker args (`#1021 <https://github.com/ros2/launch/issues/1021>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1013 <https://github.com/ros2/launch/issues/1013>`_)
* Contributors: Michael Carroll, manbujingxindele

3.10.1 (2026-09-02)
-------------------

3.10.0 (2026-05-07)
-------------------
* Fix Pytest 8/9 compatibility and coroutine leaks in launch_pytest (`#972 <https://github.com/ros2/launch/issues/972>`_)
* Contributors: Michael Carroll

3.9.7 (2026-04-09)
------------------
* fix regressions (`#959 <https://github.com/ros2/launch/issues/959>`_)
* fix: add get_launch_test_fixture_scope for pytest compatibility (`#949 <https://github.com/ros2/launch/issues/949>`_)
* Contributors: Daisuke Nishimatsu, Michael Carlstrom

3.9.6 (2026-01-12)
------------------

3.9.5 (2025-11-07)
------------------

3.9.4 (2025-10-17)
------------------
* Switch osrf_pycommon dependency to system package (`#817 <https://github.com/ros2/launch/issues/817>`_)
* Contributors: Scott K Logan

3.9.3 (2025-10-06)
------------------

3.9.2 (2025-07-29)
------------------
* Fix Setuptoolsdeprecations (`#898 <https://github.com/ros2/launch/issues/898>`_)
* Contributors: mosfet80

3.9.1 (2025-06-19)
------------------
* Make sure to install py.typed files (`#886 <https://github.com/ros2/launch/issues/886>`_)
* Add remaining `py.typed` (`#884 <https://github.com/ros2/launch/issues/884>`_)
* Allow Path in substitutions, instead of requiring cast to str (`#873 <https://github.com/ros2/launch/issues/873>`_)
* fix(launch_pytest): prevent re-wrapping test funtions on re-run (`#855 <https://github.com/ros2/launch/issues/855>`_)
* Contributors: Christophe Bedard, David Revay, Emerson Knapp, Michael Carlstrom

3.9.0 (2025-04-24)
------------------

3.8.1 (2025-04-18)
------------------

3.8.0 (2025-02-27)
------------------
* Cleanup the launch dependencies. (`#819 <https://github.com/ros2/launch/issues/819>`_)
* Contributors: Chris Lalancette

3.7.1 (2024-12-20)
------------------

3.7.0 (2024-11-20)
------------------
* Add test_xmllint to all of the ament_python packages. (`#804 <https://github.com/ros2/launch/issues/804>`_)
* Contributors: Chris Lalancette

3.6.1 (2024-07-29)
------------------
* Switch to using an rclpy context manager. (`#787 <https://github.com/ros2/launch/issues/787>`_)
* Contributors: Chris Lalancette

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
* Switch tryfirst/trylast to hookimpl.
* Contributors: Chris Lalancette

3.4.0 (2024-02-07)
------------------

3.3.0 (2024-01-24)
------------------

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
* Drop unused data_files entry for example_processes (`#680 <https://github.com/ros2/launch/issues/680>`_)
* Spelling correction
* [rolling] Update maintainers - 2022-11-07 (`#671 <https://github.com/ros2/launch/issues/671>`_)
* Contributors: Audrow Nash, Geoffrey Biggs, Scott K Logan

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

0.23.0 (2022-03-30)
-------------------

0.22.0 (2022-03-28)
-------------------

0.21.1 (2022-03-01)
-------------------

0.21.0 (2022-01-14)
-------------------

0.20.0 (2021-11-29)
-------------------
* Update maintainers to Aditya Pande and Michel Hidalgo (`#559 <https://github.com/ros2/launch/issues/559>`_)
* [launch_pytest] Modify how wait_for_output()/wait_for_stderr() work, add assert\_*() alternatives (`#553 <https://github.com/ros2/launch/issues/553>`_)
* Updated maintainers (`#555 <https://github.com/ros2/launch/issues/555>`_)
* * [launch_pytest] Fix issue when colcon --retest-until-fail flag is used (`#552 <https://github.com/ros2/launch/issues/552>`_)
* First prototype of native pytest plugin for launch based tests (`#528 <https://github.com/ros2/launch/issues/528>`_)
* Contributors: Aditya Pande, Audrow Nash, Ivan Santiago Paunovic

0.19.0 (2021-07-15)
-------------------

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

0.13.0 (2020-11-04)
-------------------

0.12.0 (2020-08-18)
-------------------

0.11.1 (2020-08-14)
-------------------

0.11.0 (2020-08-04)
-------------------

0.10.2 (2020-05-26)
-------------------

0.10.1 (2020-05-08)
-------------------

0.10.0 (2020-04-24)
-------------------

0.9.5 (2019-11-13)
------------------

0.9.4 (2019-11-08)
------------------

0.9.3 (2019-10-23 22:36)
------------------------

0.9.2 (2019-10-23 17:49)
------------------------

0.9.1 (2019-09-18)
------------------

0.8.3 (2019-05-29)
------------------

0.8.2 (2019-05-20)
------------------

0.8.1 (2019-05-08)
------------------

0.8.0 (2019-04-13)
------------------

0.7.3 (2018-12-12)
------------------

0.7.0 (2018-11-16)
------------------

0.6.0 (2018-08-20)
------------------

0.5.2 (2018-07-17)
------------------

0.5.1 (2018-06-27)
------------------

0.5.0 (2018-06-19)
------------------

0.4.0 (2017-12-08)
------------------
