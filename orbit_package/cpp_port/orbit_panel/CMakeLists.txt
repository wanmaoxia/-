cmake_minimum_required(VERSION 3.0.2)
project(orbit_panel)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-O2 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  message_filters
)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp mavros_msgs sensor_msgs nav_msgs geometry_msgs message_filters
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(orbit_panel
  src/orbit_panel.cpp
  src/detect.cpp
)
target_link_libraries(orbit_panel ${catkin_LIBRARIES})
add_dependencies(orbit_panel ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
