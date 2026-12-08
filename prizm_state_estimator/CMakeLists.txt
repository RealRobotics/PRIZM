cmake_minimum_required(VERSION 3.8)
project(prizm_state_estimator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(prizm_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

add_executable(state_estimator
  src/state_estimator.cpp
  src/main.cpp
)

ament_target_dependencies(state_estimator
  prizm_interfaces
  rclcpp
  std_msgs
  geometry_msgs
  tf2_ros
)

install(TARGETS
  state_estimator
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  set(AMENT_LINT_AUTO_EXCLUDE ament_cmake_clang_format)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_clang_format QUIET)
  if(ament_cmake_clang_format_FOUND)
    ament_clang_format(
      CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format"
      src
      test
      include/prizm_state_estimator/state_estimator.hpp
    )
  endif()

  set(TEST_FILES
    test/test.cpp
    src/state_estimator.cpp
  )

  ament_add_gtest_executable(state_estimator_test ${TEST_FILES})

  target_include_directories(state_estimator_test PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  target_compile_definitions(state_estimator_test PRIVATE
    TEST_PARAMS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/test.yaml"
  )

  ament_target_dependencies(state_estimator_test
    prizm_interfaces
    rclcpp
    std_msgs
    geometry_msgs
    tf2_ros
  )

  ament_add_gtest_test(state_estimator_test)

endif()

ament_package()
