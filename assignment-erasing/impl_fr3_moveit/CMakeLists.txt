cmake_minimum_required(VERSION 3.8)
project(impl_fr3_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

## Find all dependencies:
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_move_group REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# TODO: Add for the exercise in Part 2:
# find_package(std_msgs REQUIRED)
# find_package(OpenCV REQUIRED)
# find_package(cv_bridge REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  rclcpp
  moveit_ros_planning_interface
  moveit_ros_move_group
  sensor_msgs
  geometry_msgs
  # TODO: Add for the exercise in Part 2:
  # OpenCV
  # cv_bridge
  # std_msgs
)

## Add node executable and include its dependencies to the build:
add_executable(moveit_fr3_program_node ros/src/moveit_fr3_program_node.cpp)
target_include_directories(moveit_fr3_program_node PUBLIC ros/include)
ament_target_dependencies(moveit_fr3_program_node ${THIS_PACKAGE_INCLUDE_DEPENDS})

## Install node executable:
install(TARGETS 
    moveit_fr3_program_node
  DESTINATION lib/${PROJECT_NAME})

## Install all launch files:
install(DIRECTORY 
  ros/launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
