cmake_minimum_required(VERSION 3.22)
project(usv_fcu_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wall>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wextra>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wpedantic>
)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_velocity_smoother REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(thrust_controller STATIC src/thrust_controller.cpp src/safety_monitor.cpp
  src/propulsion_monitor.cpp src/hold_reverse_guard.cpp)
target_include_directories(thrust_controller PUBLIC include)
ament_target_dependencies(thrust_controller geometry_msgs)
add_library(ntrip_client_core STATIC src/ntrip_client.cpp)
target_include_directories(ntrip_client_core PUBLIC include)
add_library(velocity_smoother_gate STATIC src/velocity_smoother_gate.cpp)
target_include_directories(velocity_smoother_gate PUBLIC include)
add_executable(fcu_bridge_node src/fcu_bridge_node.cpp)
target_link_libraries(fcu_bridge_node thrust_controller)
ament_target_dependencies(fcu_bridge_node rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs mavros_msgs
  tf2_ros tf2_geometry_msgs)
add_executable(ntrip_rtcm_node src/ntrip_rtcm_node.cpp)
target_link_libraries(ntrip_rtcm_node ntrip_client_core)
ament_target_dependencies(ntrip_rtcm_node rclcpp sensor_msgs std_msgs mavros_msgs)
add_executable(stamped_velocity_smoother src/stamped_velocity_smoother.cpp)
target_link_libraries(stamped_velocity_smoother velocity_smoother_gate)
ament_target_dependencies(stamped_velocity_smoother
  rclcpp rclcpp_lifecycle nav2_msgs nav2_velocity_smoother std_msgs)
install(TARGETS fcu_bridge_node ntrip_rtcm_node stamped_velocity_smoother
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_thrust_controller test/test_thrust_controller.cpp)
  target_link_libraries(test_thrust_controller thrust_controller)
  ament_add_gtest(test_safety_monitor test/test_safety_monitor.cpp)
  target_link_libraries(test_safety_monitor thrust_controller)
  ament_add_gtest(test_propulsion_monitor test/test_propulsion_monitor.cpp)
  target_link_libraries(test_propulsion_monitor thrust_controller)
  ament_add_gtest(test_hold_reverse_guard test/test_hold_reverse_guard.cpp)
  target_link_libraries(test_hold_reverse_guard thrust_controller)
  ament_add_gtest(test_direct_thrust_gate test/test_direct_thrust_gate.cpp)
  target_link_libraries(test_direct_thrust_gate thrust_controller)
  ament_add_gtest(test_ntrip_client test/test_ntrip_client.cpp)
  target_link_libraries(test_ntrip_client ntrip_client_core)
  ament_add_gtest(test_velocity_smoother_gate test/test_velocity_smoother_gate.cpp)
  target_link_libraries(test_velocity_smoother_gate velocity_smoother_gate)
endif()

ament_package()
