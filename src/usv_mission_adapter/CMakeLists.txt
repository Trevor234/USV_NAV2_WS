cmake_minimum_required(VERSION 3.22)
project(usv_mission_adapter LANGUAGES CXX)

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
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)

find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(mission STATIC src/mission.cpp)
target_include_directories(mission PUBLIC include)

add_executable(mission_adapter_node src/mission_adapter_node.cpp)
target_link_libraries(mission_adapter_node mission)
ament_target_dependencies(mission_adapter_node rclcpp rclcpp_action nav2_msgs geometry_msgs
  geographic_msgs mavros_msgs nav_msgs std_msgs)
install(TARGETS mission_adapter_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission test/test_mission.cpp)
  target_link_libraries(test_mission mission)
endif()

ament_package()
