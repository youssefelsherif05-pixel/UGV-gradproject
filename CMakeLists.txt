cmake_minimum_required(VERSION 3.5)
project(articubot_one)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY config description launch worlds maps rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/frontier_explorer.py
  scripts/ps5_control.py
  scripts/person_detector.py
  scripts/ugv_dashboard.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
