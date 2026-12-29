cmake_minimum_required(VERSION 3.8)
project(uav_autopilot)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 没有指定编译类型时也打开优化
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(uav_core REQUIRED)
find_package(uav_interfaces REQUIRED)

include_directories(include)

# Gazebo 里的内置飞控，插件在 uav_gz_plugins
add_executable(gz_autopilot_node src/gz_autopilot_node.cpp)
ament_target_dependencies(
  gz_autopilot_node
  rclcpp
  nav_msgs
  ros_gz_interfaces
  uav_core
  uav_interfaces
)

# PX4。px4_msgs 要和 PX4 的版本一致，不在 apt 源里，要自己下载到工作空间，见 doc/px4_sitl_launch.md。没有就跳过
find_package(px4_msgs QUIET)
if(px4_msgs_FOUND)
  add_executable(px4_autopilot_node src/px4_autopilot_node.cpp)
  ament_target_dependencies(
    px4_autopilot_node
    rclcpp
    nav_msgs
    px4_msgs
    uav_core
    uav_interfaces
  )
  install(TARGETS px4_autopilot_node DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "没有找到 px4_msgs，不编译 px4_autopilot_node。只用内置飞控的话不需要它")
endif()

install(TARGETS
  gz_autopilot_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME})

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_px4_frames test/test_px4_frames.cpp)
  ament_target_dependencies(test_px4_frames uav_core)

  find_package(ament_lint_auto REQUIRED)
  # 大括号和缩进沿用 Learning_ROS2_Foxy_FromZXZ 的写法（见仓库根目录 .clang-format），
  # 与 ament 默认的格式检查规则不同，所以关掉格式类检查
  set(AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_copyright
    ament_cmake_flake8
    ament_cmake_pep257)
  ament_lint_auto_find_test_dependencies()
endif()

# 其他功能包要用 include/ 里的头文件
ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_dependencies(rclcpp nav_msgs uav_core uav_interfaces)

ament_package()
