cmake_minimum_required(VERSION 3.0.2)
project(micovio_sdk)

## Compile as C++14
add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  tf2_ros
  nav_msgs
  sensor_msgs
  std_msgs
  message_generation
)

add_message_files(FILES Status.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp tf2_ros nav_msgs sensor_msgs std_msgs message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# 核心库：串口 + 解析，无 ROS 依赖（为 ROS2 迁移保留可移植性）
add_library(micovio_core
  src/serial_port.cpp
  src/mavlink_parser.cpp
  src/serial_scanner.cpp
)
target_include_directories(micovio_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

add_executable(micovio_node src/micovio_node.cpp)
add_dependencies(micovio_node ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(micovio_node
  micovio_core
  ${catkin_LIBRARIES}
)

install(TARGETS micovio_node micovio_core
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

## 测试
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(test_parser test/test_parser.cpp)
  if(TARGET test_parser)
    target_include_directories(test_parser PRIVATE include)
    target_link_libraries(test_parser micovio_core ${catkin_LIBRARIES})
  endif()
endif()
