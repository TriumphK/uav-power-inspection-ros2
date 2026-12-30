cmake_minimum_required(VERSION 3.8)
project(uav_rl_landing)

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
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(uav_core REQUIRED)

include_directories(include)

# 强化学习
add_executable(train_landing src/train_landing.cpp)
ament_target_dependencies(
  train_landing
  uav_core
  Eigen3
)
target_link_libraries(train_landing Threads::Threads)

# 自动调规则法的参数
add_executable(tune_rule src/tune_rule.cpp)
ament_target_dependencies(
  tune_rule
  uav_core
)
target_link_libraries(tune_rule Threads::Threads)

# 规则法和网络做同一批题
add_executable(landing_exam src/landing_exam.cpp)
ament_target_dependencies(
  landing_exam
  uav_core
)
target_link_libraries(landing_exam Threads::Threads)

install(TARGETS
  train_landing
  tune_rule
  landing_exam
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME})

install(DIRECTORY
  policies
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_policy test/test_policy.cpp TIMEOUT 300)
  ament_target_dependencies(test_policy uav_core Eigen3)
  target_link_libraries(test_policy Threads::Threads)
  target_compile_definitions(test_policy PRIVATE POLICY_DIR="${CMAKE_CURRENT_SOURCE_DIR}/policies")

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
ament_export_dependencies(eigen3_cmake_module Eigen3 uav_core)

ament_package()
