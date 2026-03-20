cmake_minimum_required(VERSION 3.0.2)
project(robo_teleop)
 
find_package(catkin REQUIRED COMPONENTS
  joy
  roscpp
  rospy
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS
)

include_directories(
  ../../../../devel/include
  ${catkin_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME} src/robo_teleop.cpp)
target_link_libraries( ${PROJECT_NAME} ${catkin_LIBRARIES})
