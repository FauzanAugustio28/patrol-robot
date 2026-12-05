cmake_minimum_required(VERSION 3.8)
project(patrol_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(patrol_teleop_node src/patrol_teleop_node.cpp src/input.cpp)
target_compile_features(patrol_teleop_node PUBLIC cxx_std_17)
ament_target_dependencies(
  patrol_teleop_node
  rclcpp
  geometry_msgs
  std_srvs
)

install(TARGETS patrol_teleop_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto QUIET)
  if(ament_lint_auto_FOUND)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_package()
