################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 2.8.3)
project(re_perceive_depth)

add_compile_options(-std=c++11)

################################################################################
# Find catkin packages and libraries for catkin and system dependencies
################################################################################
find_package(catkin REQUIRED
  COMPONENTS
    roscpp
    sensor_msgs
    actionlib_msgs
    message_generation
    aricc_utils
    aricc_vision_msgs
    re_arm_utils
    pcl_conversions
    pcl_ros
    re_segmentation_utils
)

################################################################################
# Setup for python modules and scripts
################################################################################

################################################################################
# Declare ROS messages, services and actions
################################################################################
add_action_files(
  DIRECTORY action
  FILES Depth.action
)

generate_messages(
  DEPENDENCIES
  actionlib_msgs
)

################################################################################
## Declare ROS dynamic reconfigure parameters
################################################################################
generate_dynamic_reconfigure_options(
  cfg/Controller.cfg
)

################################################################################
# Declare catkin specific configuration to be passed to dependent projects
################################################################################
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    actionlib_msgs
    message_runtime
)

################################################################################
# Build
################################################################################
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(re_perceive_depth_server src/re_perceive_depth.cpp)
add_dependencies(re_perceive_depth_server ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(re_perceive_depth_server ${catkin_LIBRARIES})

add_executable(re_perceive_depth_controller src/controller.cpp)
target_link_libraries(re_perceive_depth_controller ${catkin_LIBRARIES})

################################################################################
# Install
################################################################################
install(TARGETS re_perceive_depth_server
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

################################################################################
# Test
################################################################################
