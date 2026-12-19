cmake_minimum_required(VERSION 3.8)
project(my_mapping_launcher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
set(mapping_dependencies
  rclcpp diagnostic_msgs geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs
  tf2 tf2_geometry_msgs tf2_ros)
foreach(dependency IN LISTS mapping_dependencies)
  find_package(${dependency} REQUIRED)
endforeach()
add_executable(boat_mapper src/boat_mapper.cpp)
target_compile_features(boat_mapper PRIVATE cxx_std_17)
ament_target_dependencies(boat_mapper ${mapping_dependencies})
install(TARGETS boat_mapper DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
