################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 2.8.3)
project(re_pick_object)

add_compile_options(-std=c++11)

################################################################################
# Find catkin packages and libraries for catkin and system dependencies
################################################################################
find_package(catkin REQUIRED
  COMPONENTS
    roscpp
    actionlib_msgs
    message_generation
    aricc_utils
    aricc_vision_msgs
    re_arm_utils
    pick_and_place_control
    tf2
    tf2_ros
    gripper_controls

    moveit_msgs
    moveit_core
    moveit_ros_perception
    moveit_ros_planning_interface
    
    splackie_speaker
)

################################################################################
# Setup for python modules and scripts
################################################################################

################################################################################
# Declare ROS messages, services and actions
################################################################################
add_action_files(
  DIRECTORY action
  FILES Load.action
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
    pick_and_place_control
    tf2
    tf2_ros
    gripper_controls

    moveit_msgs
    moveit_core
    moveit_ros_planning_interface
    moveit_ros_perception

    splackie_speaker
)

################################################################################
# Build
################################################################################
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME}_server src/re_pick_object.cpp)
add_dependencies(${PROJECT_NAME}_server ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}_server ${catkin_LIBRARIES})

add_executable(${PROJECT_NAME}_controller src/controller.cpp)
target_link_libraries(${PROJECT_NAME}_controller ${catkin_LIBRARIES})


################################################################################
# Install
################################################################################
install(TARGETS ${PROJECT_NAME}_server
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
