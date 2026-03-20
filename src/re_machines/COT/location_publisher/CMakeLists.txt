################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.10)
project(location_publisher)

add_compile_options(-std=c++11)

################################################################################
# Find catkin packages and libraries for catkin and system dependencies
################################################################################
find_package(catkin REQUIRED
  COMPONENTS
    roscpp
    tf
    cmake_modules
)
find_package(PkgConfig REQUIRED)
#find_package(yaml-cpp REQUIRED)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

set(YAML_CPP_INCLUDE_DIR ${YAML_CPP_INCLUDE_DIRS})

################################################################################
# Setup for python modules and scripts
################################################################################

################################################################################
# Declare ROS messages, services and actions
################################################################################

################################################################################
## Declare ROS dynamic reconfigure parameters
################################################################################

################################################################################
# Declare catkin specific configuration to be passed to dependent projects
################################################################################
catkin_package(
  INCLUDE_DIRS include
)

################################################################################
# Build
################################################################################
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR} #new
)

link_directories(${YAML_CPP_LIBRARY_DIRS})
link_libraries(${YAML_CPP_LIBRARIES})

add_executable(location_publisher src/location_publisher.cpp)
add_dependencies(location_publisher ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(location_publisher ${catkin_LIBRARIES} 
# ${YAML_CPP_LIBRARIES}
)

################################################################################
# Install
################################################################################

################################################################################
# Test
################################################################################
