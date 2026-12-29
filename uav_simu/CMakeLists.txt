cmake_minimum_required(VERSION 3.8)
project(uav_simu)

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
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(uav_autopilot REQUIRED)
find_package(uav_core REQUIRED)
find_package(uav_fleet REQUIRED)
find_package(uav_interfaces REQUIRED)

# 不用 Gazebo 的快速仿真
add_executable(fast_sim_node src/fast_sim_node.cpp)
ament_target_dependencies(
  fast_sim_node
  rclcpp
  nav_msgs
  rosgraph_msgs
  uav_autopilot
  uav_core
  uav_fleet
  uav_interfaces
)
target_link_libraries(fast_sim_node yaml-cpp::yaml-cpp)

# 顶上带停机坪的机器人
add_executable(platform_node src/platform_node.cpp)
ament_target_dependencies(
  platform_node
  rclcpp
  geometry_msgs
  nav_msgs
  uav_autopilot
  uav_core
  uav_interfaces
)

install(TARGETS
  fast_sim_node
  platform_node
  DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(uav_simu)

install(PROGRAMS
  scripts/flight_trial.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  config
  launch
  meshes
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_world test/test_world.py TIMEOUT 120)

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

ament_package()
