cmake_minimum_required(VERSION 3.8)
project(uav_fleet)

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
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(uav_autopilot REQUIRED)
find_package(uav_core REQUIRED)
find_package(uav_interfaces REQUIRED)

include_directories(include)

# 单机状态机，每架一个
add_executable(uav_agent_node src/uav_agent_node.cpp)
ament_target_dependencies(
  uav_agent_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  std_msgs
  tf2_ros
  uav_autopilot
  uav_core
  uav_interfaces
)
target_link_libraries(uav_agent_node yaml-cpp::yaml-cpp)

# 编队管理，整个编队一个
add_executable(fleet_manager_node src/fleet_manager_node.cpp)
ament_target_dependencies(
  fleet_manager_node
  rclcpp
  nav_msgs
  std_msgs
  visualization_msgs
  uav_autopilot
  uav_core
  uav_interfaces
)
target_link_libraries(fleet_manager_node yaml-cpp::yaml-cpp)

install(TARGETS
  uav_agent_node
  fleet_manager_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME})

ament_python_install_package(uav_fleet)

install(PROGRAMS
  scripts/uavctl.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_client test/test_client.py TIMEOUT 60)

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
ament_export_dependencies(rclcpp yaml-cpp uav_autopilot uav_core uav_interfaces)

ament_package()
