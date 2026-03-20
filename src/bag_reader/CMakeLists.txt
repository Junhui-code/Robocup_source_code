cmake_minimum_required(VERSION 3.0.2)
project(bag_reader)

## Compile as C++11, for consistency with ROS Kinetic and newer
add_compile_options(-std=c++11)

# Find catkin and any other necessary ROS packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosbag
  atwork_commander_msgs  # Ensure this package contains the message definitions
)

# Declare a catkin package and specify its dependencies
catkin_package(
  CATKIN_DEPENDS roscpp rosbag atwork_commander_msgs
)

# Include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ executable
add_executable(${PROJECT_NAME}_node src/bag_reader.cpp)

## Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
)

include_directories(
  include  # Assuming the RCworkTask.h is in the 'include' directory of your package
  ${catkin_INCLUDE_DIRS}
)
