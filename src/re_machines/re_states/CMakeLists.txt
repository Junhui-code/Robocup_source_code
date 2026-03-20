cmake_minimum_required(VERSION 3.0.2)
project(re_states)

################################################################################
# Find catkin packages and libraries for catkin and system dependencies
################################################################################
find_package(catkin REQUIRED
  COMPONENTS
   roscpp
   geometry_msgs
   trajectory_msgs   
   base_local_move
   base_global_move
   base_alignment
   actionlib
)

################################################################################
# Declare catkin specific configuration to be passed to dependent projects
################################################################################
catkin_package(
  INCLUDE_DIRS
   include
  LIBRARIES
   ${PROJECT_NAME}
  CATKIN_DEPENDS
   geometry_msgs
   trajectory_msgs
   actionlib
  DEPENDS
   
   
   base_local_move
   base_global_move
   base_alignment
)

################################################################################
# Build
################################################################################
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_definitions(-fpermissive)

add_library(${PROJECT_NAME}
  src/enum_aliases.cpp
  src/navigation_states.cpp
  src/manipulation_states.cpp
  src/action_states.cpp
)
add_dependencies(${PROJECT_NAME}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

################################################################################
# Install
################################################################################
install(DIRECTORY ros/include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(
  TARGETS
    ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

################################################################################
# Test
################################################################################
