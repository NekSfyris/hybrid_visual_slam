cmake_minimum_required(VERSION 2.8.3)
project(dataset_maker)

find_package(catkin REQUIRED COMPONENTS
  OpenCV REQUIRED
  roscpp
  std_msgs
  sensor_msgs
  message_generation
  cv_bridge
  ${ROS_CXX_DEPENDENCIES}
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs message_runtime sensor_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS})

cmake_policy(SET CMP0046 NEW)

add_executable(dataset_maker src/dataset_maker.cpp)
target_link_libraries(dataset_maker ${catkin_LIBRARIES})
target_link_libraries(dataset_maker ${OpenCV_LIBS})

install(TARGETS dataset_maker
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

