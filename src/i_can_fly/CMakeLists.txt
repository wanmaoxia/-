cmake_minimum_required(VERSION 3.0.2)
project(i_can_fly)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  livox_ros_driver2
  pcl_conversions
  geometry_msgs
  mavros_msgs
  nav_msgs
  tf
  actionlib
  move_base_msgs
  image_transport
  visualization_msgs
)

find_package(PCL REQUIRED COMPONENTS common filters search segmentation)

catkin_package()

add_executable(livox_to_pointcloud2 src/change_pcl.cpp)
add_dependencies(livox_to_pointcloud2 ${catkin_EXPORTED_TARGETS})
target_include_directories(livox_to_pointcloud2 PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(livox_to_pointcloud2 ${catkin_LIBRARIES})

add_executable(pointcloud_node src/pcl_node.cpp)
target_include_directories(pointcloud_node PRIVATE
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(pointcloud_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(world_frame_node src/world_frame.cpp)
target_include_directories(world_frame_node PRIVATE ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
target_link_libraries(world_frame_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(avoidance_node src/avoidance.cpp)
target_include_directories(avoidance_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(avoidance_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})

# 穿环节点（独立进程，避障到达交换点后接手）
# 依赖只到 header-only 的 ring_detect.h / ring_pass.hpp，不需要额外链接。
add_executable(ring_node src/ring_node.cpp)
target_include_directories(ring_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(ring_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/vision_node.py
  scripts/vision_mission_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
