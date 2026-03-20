cmake_minimum_required(VERSION 2.8.3)
project(aricc_test)
set(ROS_BUILD_TYPE Release)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED
  COMPONENTS
   roscpp
   std_msgs
   geometry_msgs
   aricc_utils
   actionlib
   actionlib_msgs
   atwork_commander_msgs
   re_states
   aricc_rcwork_task
   tf
   pick_and_place_control
   splackie_speaker
)
include_directories( include ${catkin_INCLUDE_DIRS})

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES aricc_bnt
  CATKIN_DEPENDS
    roscpp
    atwork_commander_msgs
    tf
    pick_and_place_control
    splackie_speaker
#  DEPENDS system_lib
)

add_executable(${PROJECT_NAME} src/main.cpp)
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})

add_executable(main_nav src/main_nav.cpp)
target_link_libraries(main_nav ${catkin_LIBRARIES})

add_executable(main_ori src/main_ori.cpp)
target_link_libraries(main_ori ${catkin_LIBRARIES})
