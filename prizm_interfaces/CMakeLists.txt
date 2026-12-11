cmake_minimum_required(VERSION 3.8)
project(prizm_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)


set(msg_files
    "msg/ClawExtension.msg"
    "msg/HitechAngle.msg"
    "msg/HitechPosition.msg"
    "msg/StreamSettings.msg"
    "msg/HitechStatus.msg"
)

set(srv_files
    "srv/ReleaseEStop.srv"
    "srv/GetClawExtension.srv"
    "srv/GetHitechAngle.srv"
    "srv/SetClawExtension.srv"
    "srv/SetHitechAngle.srv"
    "srv/SetStreamRegisters.srv"
    "srv/SetHitechPosition.srv"
    "srv/SetLimitPWM.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES builtin_interfaces std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
