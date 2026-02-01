cmake_minimum_required(VERSION 3.0.2)
project(uav_pso_planner)

## Compile as C++14 or C++17
add_compile_options(-std=c++14)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  nav_msgs
  mavros_msgs
)

## Find Eigen3 for matrix operations
find_package(Eigen3 REQUIRED)

## System dependencies are found with CMake's conventions
## include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

## Declare a catkin package
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES uav_pso_planner
#  CATKIN_DEPENDS roscpp geometry_msgs nav_msgs mavros_msgs
#  DEPENDS system_lib
)

## Build the node
add_executable(pso_planner_node src/pso_planner_node.cpp)

## Specify libraries to link a library or executable target against
target_link_libraries(pso_planner_node
  ${catkin_LIBRARIES}
)

add_executable(offboard_trigger_node src/offboard_trigger_node.cpp)
target_link_libraries(offboard_trigger_node
  ${catkin_LIBRARIES}
)

## Install targets
install(TARGETS pso_planner_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
