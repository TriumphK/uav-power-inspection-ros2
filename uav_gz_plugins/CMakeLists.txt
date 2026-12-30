cmake_minimum_required(VERSION 3.8)
project(uav_gz_plugins)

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
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED)
find_package(uav_core REQUIRED)

# gz-transport 和 gz-msgs 由 gz-sim 带进来
add_library(uav_autopilot_system SHARED src/autopilot_system.cpp)
ament_target_dependencies(uav_autopilot_system uav_core)
target_link_libraries(uav_autopilot_system gz-sim::gz-sim gz-plugin::register)

add_library(uav_gimbal_system SHARED src/gimbal_system.cpp)
target_link_libraries(uav_gimbal_system gz-sim::gz-sim gz-plugin::register)

install(TARGETS uav_autopilot_system uav_gimbal_system DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)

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
