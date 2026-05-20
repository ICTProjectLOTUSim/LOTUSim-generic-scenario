cmake_minimum_required(VERSION 3.8)
project(lotusim_x500_cpp_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lotusim_msgs REQUIRED)

add_executable(lotusim_x500_keyboard_control
  src/lotusim_x500_keyboard_control.cpp
)

ament_target_dependencies(lotusim_x500_keyboard_control
  rclcpp
  rclcpp_action
  geometry_msgs
  lotusim_msgs
)

install(TARGETS
  lotusim_x500_keyboard_control
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
