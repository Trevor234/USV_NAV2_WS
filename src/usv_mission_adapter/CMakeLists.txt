cmake_minimum_required(VERSION 3.22)
project(usv_mission_adapter LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wall>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wextra>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wpedantic>
)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MissionStatus.msg"
  "srv/SubmitMissionJson.srv"
  DEPENDENCIES std_msgs
)

add_library(mission STATIC
  src/mission.cpp
  src/mission_plan.cpp
  src/mission_executor.cpp
  src/telemetry.cpp
)
target_include_directories(mission PUBLIC include)
target_link_libraries(mission PUBLIC nlohmann_json::nlohmann_json)

add_library(ws_gateway STATIC src/ws_gateway.cpp)
target_include_directories(ws_gateway PUBLIC include)
target_link_libraries(ws_gateway PRIVATE Boost::headers Threads::Threads)

add_executable(mission_adapter_node src/mission_adapter_node.cpp)
target_link_libraries(mission_adapter_node mission ws_gateway nlohmann_json::nlohmann_json)
ament_target_dependencies(mission_adapter_node
  rclcpp rclcpp_action nav2_msgs geometry_msgs geographic_msgs
  mavros_msgs nav_msgs sensor_msgs std_msgs tf2_ros tf2_geometry_msgs)

rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")
target_link_libraries(mission_adapter_node "${cpp_typesupport_target}")

install(TARGETS mission_adapter_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_mission test/test_mission.cpp)
  target_link_libraries(test_mission mission)

  ament_add_gtest(test_mission_plan test/test_mission_plan.cpp)
  target_link_libraries(test_mission_plan mission nlohmann_json::nlohmann_json)
  target_compile_definitions(test_mission_plan PRIVATE
    LAKE_MISSIONS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../usv_nav2_bringup/missions/lake_trials/json")

  ament_add_gtest(test_mission_executor test/test_mission_executor.cpp)
  target_link_libraries(test_mission_executor mission)

  ament_add_gtest(test_ws_gateway test/test_ws_gateway.cpp)
  target_link_libraries(test_ws_gateway ws_gateway Boost::headers Threads::Threads)

  ament_add_gtest(test_telemetry test/test_telemetry.cpp)
  target_link_libraries(test_telemetry mission nlohmann_json::nlohmann_json)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
