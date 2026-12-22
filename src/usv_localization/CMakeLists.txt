cmake_minimum_required(VERSION 3.22)
project(usv_localization LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wall>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wextra>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wpedantic>
)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(odom_tf_bridge STATIC src/odom_tf_bridge.cpp)
target_include_directories(odom_tf_bridge PUBLIC include)
ament_target_dependencies(odom_tf_bridge mavros_msgs nav_msgs sensor_msgs geometry_msgs tf2 tf2_geometry_msgs)
add_executable(odom_tf_bridge_node src/odom_tf_bridge_node.cpp)
target_link_libraries(odom_tf_bridge_node odom_tf_bridge)
ament_target_dependencies(odom_tf_bridge_node rclcpp mavros_msgs sensor_msgs std_msgs tf2_ros)
install(TARGETS odom_tf_bridge_node DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/covariance_injector DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_odom_tf_bridge test/test_odom_tf_bridge.cpp)
  target_link_libraries(test_odom_tf_bridge odom_tf_bridge)
  ament_add_pytest_test(test_covariance_injector test/test_covariance_injector.py)
endif()

ament_package()
