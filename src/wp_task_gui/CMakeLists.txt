################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.10)
project(wp_task_gui)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

################################################################################
# Find catkin packages and libraries for catkin and system dependencies
################################################################################
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  tf
  aricc_utils
  geometry_msgs
  base_alignment
  base_local_move
  base_global_move
  re_states
  actionlib
  cmake_modules
)
find_package(Qt5Widgets REQUIRED)
# Find yaml-cpp package
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

# Explicitly set the include directory variable
set(YAML_CPP_INCLUDE_DIR ${YAML_CPP_INCLUDE_DIRS})

set(${PROJECT_NAME}_SRCS
  src/main.cpp
  src/main_window.cpp
  src/qnode.cpp
)

set(${PROJECT_NAME}_HDRS
  include/${PROJECT_NAME}/main_window.h
  include/${PROJECT_NAME}/qnode.h
)

set(${PROJECT_NAME}_UIS
  ui/main_window_wp.ui
)

set(${PROJECT_NAME}_RESOURCES
  #resources/images.qrc
)

set(${PROJECT_NAME}_INCLUDE_DIRECTORIES
  "${CATKIN_DEVEL_PREFIX}/${CATKIN_GLOBAL_INCLUDE_DESTINATION}/${PROJECT_NAME}"
)

if(NOT EXISTS ${${PROJECT_NAME}_INCLUDE_DIRECTORIES})
  file(MAKE_DIRECTORY ${${PROJECT_NAME}_INCLUDE_DIRECTORIES})
endif()

################################################################################
# Setup for python modules and scripts
################################################################################

################################################################################
# Declare ROS messages, services and actions
################################################################################

################################################################################
# Declare ROS dynamic reconfigure parameters
################################################################################

################################################################################
# Declare catkin specific configuration to be passed to dependent projects
################################################################################

catkin_package(
  INCLUDE_DIRS 
    include
  LIBRARIES
   ${PROJECT_NAME}
  CATKIN_DEPENDS 
   roscpp 
   std_msgs 
   geometry_msgs
   tf
   actionlib
  DEPENDS 
   base_alignment
   base_local_move
   base_global_move
   re_states
)

qt5_wrap_cpp(${PROJECT_NAME}_MOCS     ${${PROJECT_NAME}_HDRS})
qt5_add_resources(${PROJECT_NAME}_RCC ${${PROJECT_NAME}_RESOURCES})

# ensure generated header files are being created in the devel space
set(_cmake_current_binary_dir "${CMAKE_CURRENT_BINARY_DIR}")
set(CMAKE_CURRENT_BINARY_DIR ${wp_task_gui_INCLUDE_DIRECTORIES})

qt5_wrap_ui(${PROJECT_NAME}_UIS_H ${${PROJECT_NAME}_UIS})

set(CMAKE_CURRENT_BINARY_DIR "${_cmake_current_binary_dir}")

################################################################################
# Build
################################################################################

include_directories(
  include
  ${wp_task_gui_INCLUDE_DIRECTORIES}
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR}
)

link_directories(${YAML_CPP_LIBRARY_DIRS})
link_libraries(${YAML_CPP_LIBRARIES})

add_executable(
  wp_task_gui 
    ${wp_task_gui_SRCS} 
    ${wp_task_gui_MOCS} 
    ${wp_task_gui_UIS_H} 
    ${wp_task_gui_RCC}
)

add_dependencies(
  wp_task_gui 
    ${${PROJECT_NAME}_EXPORTED_TARGETS} 
    ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(
  wp_task_gui 
  Qt5::Widgets 
  ${catkin_LIBRARIES}
)

################################################################################
## Install
################################################################################

install(TARGETS ${PROJECT_NAME}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY resources ui launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

################################################################################
# Test
################################################################################

