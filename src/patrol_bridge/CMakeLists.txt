cmake_minimum_required(VERSION 3.8)
project(patrol_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(patrol_bridge_node src/patrol_bridge_node.cpp)
add_executable(patrol_integrator_node src/patrol_integrator_node.cpp)
add_executable(patrol_gps_driver_node src/patrol_gps_driver_node.cpp)

foreach(target patrol_bridge_node patrol_integrator_node patrol_gps_driver_node)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
  target_compile_features(${target} PUBLIC cxx_std_17)
endforeach()

ament_target_dependencies(patrol_bridge_node
  rclcpp geometry_msgs sensor_msgs nav_msgs std_msgs std_srvs tf2_ros)
ament_target_dependencies(patrol_integrator_node
  rclcpp geometry_msgs sensor_msgs nav_msgs std_msgs std_srvs tf2_ros)
ament_target_dependencies(patrol_gps_driver_node
  rclcpp sensor_msgs std_msgs)

install(TARGETS patrol_bridge_node patrol_integrator_node patrol_gps_driver_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_integrator test/test_integrator.cpp)
    if(TARGET test_integrator)
      target_include_directories(test_integrator PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
      target_compile_features(test_integrator PUBLIC cxx_std_17)
    endif()
    ament_add_gtest(test_gps_parser test/test_gps_parser.cpp)
    if(TARGET test_gps_parser)
      target_include_directories(test_gps_parser PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
      target_compile_features(test_gps_parser PUBLIC cxx_std_17)
    endif()
    ament_add_gtest(test_telemetry_protocol test/test_telemetry_protocol.cpp)
    if(TARGET test_telemetry_protocol)
      target_include_directories(test_telemetry_protocol PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
      target_compile_features(test_telemetry_protocol PUBLIC cxx_std_17)
    endif()
    ament_add_gtest(test_joystick_integrator test/test_joystick_integrator.cpp)
    if(TARGET test_joystick_integrator)
      target_include_directories(test_joystick_integrator PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
      target_compile_features(test_joystick_integrator PUBLIC cxx_std_17)
    endif()
  endif()
  find_package(ament_lint_auto QUIET)
  if(ament_lint_auto_FOUND)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_package()
