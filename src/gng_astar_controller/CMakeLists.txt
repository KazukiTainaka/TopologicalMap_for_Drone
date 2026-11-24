cmake_minimum_required(VERSION 3.0.2)
project(gng_astar_controller)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  gng_mapper
  nav_msgs
  roscpp
  std_msgs
  tf2
  visualization_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs gng_mapper nav_msgs roscpp std_msgs tf2 visualization_msgs
)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(gng_astar_controller_node src/gng_astar_controller_node.cpp)
target_link_libraries(gng_astar_controller_node ${catkin_LIBRARIES})

install(TARGETS gng_astar_controller_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
