cmake_minimum_required(VERSION 3.0.2)
project(splackie_speaker)

find_package(catkin REQUIRED COMPONENTS 
  rospy 
  roscpp
  std_msgs
  message_generation
)

add_message_files(
  FILES SpeakerState.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)
  
catkin_package( 
  INCLUDE_DIRS include
  LIBRARIES speaker_lib
  CATKIN_DEPENDS 
  message_runtime
  std_msgs
)

include_directories(
  include ${catkin_INCLUDE_DIRS}
)

add_library(speaker_lib src/speaker_lib.cpp)

add_dependencies(speaker_lib ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(speaker_lib ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/splackie_player.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS speaker_lib
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION})

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})