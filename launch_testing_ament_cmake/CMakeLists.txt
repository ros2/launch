cmake_minimum_required(VERSION 3.20)

project(launch_testing_ament_cmake)

find_package(ament_cmake REQUIRED)

ament_package(
  CONFIG_EXTRAS "${PROJECT_NAME}-extras.cmake"
)

install(
  DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_copyright REQUIRED)
  ament_copyright()

  include(cmake/add_launch_test.cmake)

  ament_index_has_resource(LAUNCH_TESTING_INSTALL_PREFIX packages launch_testing)
  if(NOT LAUNCH_TESTING_INSTALL_PREFIX)
      message(FATAL_ERROR "launch_testing package not found")
  endif()

  # Test argument passing.  This test won't pass unless you give it an argument
  add_launch_test(
    "${LAUNCH_TESTING_INSTALL_PREFIX}/share/launch_testing/examples/args_launch_test.py"
    ARGS "dut_arg:=--anything"
  )

  # ament_add_test() arguments can come after ARGS and LABELS
  add_launch_test(
    test/test_forwarded_args.py
    TARGET test_forwarded_args_after_args
    ARGS "name:=Alice"
    ENV GREETING=Hola
  )
  add_launch_test(
    test/test_forwarded_args.py
    TARGET test_forwarded_args_after_labels
    ARGS "name:=Alice"
    LABELS "launch_test;forwarded_args"
    ENV GREETING=Hola
  )
  get_test_property(test_forwarded_args_after_labels LABELS _labels)
  if(NOT _labels STREQUAL "launch_test;forwarded_args")
    message(FATAL_ERROR "Unexpected labels for test_forwarded_args_after_labels: ${_labels}")
  endif()
endif()
