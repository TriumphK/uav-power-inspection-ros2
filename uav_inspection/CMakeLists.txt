cmake_minimum_required(VERSION 3.8)
project(uav_inspection)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(uav_inspection)

install(PROGRAMS
  scripts/line_inspection.py
  scripts/room_inspection.py
  scripts/solar_inspection.py
  scripts/turbine_inspection.py
  scripts/feeder_inspection.py
  scripts/yard_inspection.py
  scripts/storage_inspection.py
  scripts/score_report.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_missions test/test_missions.py TIMEOUT 120)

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
