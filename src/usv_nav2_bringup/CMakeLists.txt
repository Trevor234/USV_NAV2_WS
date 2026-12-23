cmake_minimum_required(VERSION 3.22)
project(usv_nav2_bringup LANGUAGES CXX)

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
find_package(nav2_msgs REQUIRED)
find_package(nav2_velocity_smoother REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(stamped_velocity_smoother src/stamped_velocity_smoother.cpp)
ament_target_dependencies(
  stamped_velocity_smoother rclcpp rclcpp_lifecycle nav2_msgs nav2_velocity_smoother std_msgs)
install(TARGETS stamped_velocity_smoother DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch behavior_trees missions
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".gitkeep" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(vehicle_params test/test_vehicle_params.py)
  ament_add_pytest_test(lidar_integration test/test_lidar_integration.py)
  ament_add_pytest_test(rosbag_recording test/test_rosbag_recording.py)
  ament_add_pytest_test(ntrip_integration test/test_ntrip_integration.py)
  ament_add_pytest_test(field_trial_scripts test/test_field_trial_scripts.py)
  ament_add_pytest_test(lake_trial_missions test/test_lake_trial_missions.py)
  ament_add_pytest_test(bringup_optional_stacks test/test_bringup_optional_stacks.py)
endif()

ament_package()
