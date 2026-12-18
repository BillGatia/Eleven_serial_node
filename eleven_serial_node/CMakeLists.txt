cmake_minimum_required(VERSION 3.8)
project(eleven_serial_node)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(serial_driver REQUIRED)
find_package(Threads REQUIRED)

# header-only：实现全部在 include/eleven_serial_node/serial_mcu.hpp，不编译 .so
add_library(eleven_serial_node INTERFACE)
target_include_directories(eleven_serial_node INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${serial_driver_INCLUDE_DIRS})   # serial_driver 未导出 imported target，只能透传 include 路径
target_link_libraries(eleven_serial_node INTERFACE
  ${serial_driver_LIBRARIES}
  Threads::Threads)

# 链路测试程序：固定频率发送测试帧
add_executable(serial_link_test src/serial_link_test.cpp)
target_link_libraries(serial_link_test eleven_serial_node)

# 视觉话题转串口：三个 float32（颜色、有效标志、数值）
add_executable(serial_visual_link src/serial_visual_link.cpp)
ament_target_dependencies(serial_visual_link rclcpp rcl_interfaces std_msgs)
target_link_libraries(serial_visual_link eleven_serial_node nlohmann_json::nlohmann_json)

# 双颜色视觉合并帧：14 个 float32，按可配置频率发送
add_executable(serial_visual_link_02 src/serial_visual_link_02.cpp)
ament_target_dependencies(serial_visual_link_02 rclcpp rcl_interfaces std_msgs)
target_link_libraries(serial_visual_link_02 eleven_serial_node nlohmann_json::nlohmann_json)

# FASTLIO2 里程计转串口：三个 float32（x 米、y 米、yaw 度）
add_executable(serial_lidar_link src/serial_lidar_link.cpp)
ament_target_dependencies(serial_lidar_link rclcpp rcl_interfaces nav_msgs tf2)
target_link_libraries(serial_lidar_link eleven_serial_node)

# FASTLIO2 实时二维底盘中心补偿：三个 float32（x 米、y 米、yaw 度）
add_executable(serial_lidar_link_02 src/serial_lidar_link_02.cpp)
ament_target_dependencies(serial_lidar_link_02 rclcpp rcl_interfaces nav_msgs tf2)
target_link_libraries(serial_lidar_link_02 eleven_serial_node)

install(DIRECTORY include/
  DESTINATION include)
install(TARGETS serial_link_test serial_visual_link serial_visual_link_02 serial_lidar_link serial_lidar_link_02
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS eleven_serial_node
  EXPORT eleven_serial_node_targets)
install(EXPORT eleven_serial_node_targets
  FILE eleven_serial_nodeTargets.cmake
  NAMESPACE eleven_serial_node::
  DESTINATION share/eleven_serial_node/cmake)

ament_export_targets(eleven_serial_node_targets)
ament_export_dependencies(serial_driver Threads)
ament_package()
