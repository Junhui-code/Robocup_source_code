cmake_minimum_required(VERSION 2.8.3)
project(map)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  pcl_ros
  pcl_conversions
  tf2_ros
  octomap_msgs
  #octomap
  moveit_msgs
)

find_package(OpenCV REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp sensor_msgs pcl_ros pcl_conversions tf2_ros octomap_msgs moveit_msgs #octomap
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
add_executable(map_link src/map_link.cpp)
add_executable(map src/Map.cpp)
add_executable(planning_scene src/load_planning_scene.cpp)
#add_executable(octomap_server src/octomap_server.cpp)

target_link_libraries(map 
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
target_link_libraries(map_link
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
target_link_libraries(planning_scene
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
#target_link_libraries(octomap
#  ${catkin_LIBRARIES}
#  ${OpenCV_LIBS}
#)
