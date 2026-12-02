cmake_minimum_required(VERSION 2.8.3)
project(nao_mover)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rostime
  std_msgs
  message_generation
  roscpp_serialization
  roslib
  tf2
  tf2_geometry_msgs
  tf2_ros
  geometry_msgs
)

find_package(Boost COMPONENTS system thread)
find_package(catkin REQUIRED COMPONENTS ${ROS_CXX_DEPENDENCIES})

set(CMAKE_CXX_FLAGS
   "${SSE_FLAGS} -O3 -g -std=c++0x -march=native"
)

include_directories(include ${catkin_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})
link_directories(${catkin_LIBRARY_DIRS})

catkin_package(CATKIN_DEPENDS roscpp geometry_msgs tf2 tf2_geometry_msgs tf2_ros message_runtime std_msgs naoqi_bridge_msgs sensor_msgs ${ROS_CXX_DEPENDENCIES})

add_executable(mover_node src/nao_mover_node.cpp)
target_link_libraries(mover_node boost_system boost_thread cxsparse ${catkin_LIBRARIES})
add_dependencies(mover_node ${catkin_EXPORTED_TARGETS})

install(TARGETS mover_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
