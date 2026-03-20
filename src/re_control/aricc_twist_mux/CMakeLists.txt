cmake_minimum_required(VERSION 3.0.2)
project(aricc_twist_mux)

find_package(catkin REQUIRED roscpp geometry_msgs)
set(ROS_BUILD_TYPE Release)

catkin_package(

)

include_directories(
 ${catkin_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME} src/main.cpp)
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})
