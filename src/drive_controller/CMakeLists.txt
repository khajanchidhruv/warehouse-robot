cmake_minimum_required(VERSION 3.8)
project(drive_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# safety_node: subscribes to /scan and /cmd_vel
add_executable(safety_node src/safety_node.cpp)
ament_target_dependencies(safety_node rclcpp sensor_msgs geometry_msgs)
install(TARGETS safety_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/kinematics.py DESTINATION lib/${PROJECT_NAME})

ament_package()
