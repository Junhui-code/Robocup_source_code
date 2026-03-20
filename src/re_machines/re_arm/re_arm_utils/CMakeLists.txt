################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 2.8.3)
project(re_arm_utils)

add_compile_options(-std=c++11)

################################################################################
# Find catkin packages and libraries for catkin and system dependencies
################################################################################
find_package(catkin REQUIRED
  COMPONENTS
    roscpp
    re_states
    
    dynamic_reconfigure
    geometry_msgs
    aricc_vision_msgs
    aricc_laser_pipeline
)

################################################################################
# Declare catkin specific configuration to be passed to dependent projects
################################################################################
catkin_package(
  INCLUDE_DIRS
    include
  CATKIN_DEPENDS
    dynamic_reconfigure # Default ROS packages put under 'CATKIN_DEPENDS'
  DEPENDS
    re_states
     #commented before
    aricc_laser_pipeline # Custom packages put under 'DEPENDS'
  LIBRARIES ${PROJECT_NAME}
)

################################################################################
# Build
################################################################################
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME} SHARED
  src/re_arm_utils.cpp
)

target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})


################################################################################
# Install
################################################################################
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

################################################################################
# Test
################################################################################
