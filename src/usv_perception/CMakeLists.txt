cmake_minimum_required(VERSION 3.22)
project(usv_perception LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wall>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wextra>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wpedantic>
)

option(ENABLE_UNITREE_LIDAR "Build Unitree L1 LiDAR driver" ON)
set(USE_CUDA AUTO CACHE STRING "Enable CUDA: AUTO, ON, or OFF")
set_property(CACHE USE_CUDA PROPERTY STRINGS AUTO ON OFF)
if(NOT USE_CUDA MATCHES "^(AUTO|ON|OFF)$")
  message(FATAL_ERROR "${PROJECT_NAME}: USE_CUDA must be AUTO, ON, or OFF")
endif()

set(CMAKE_CUDA_ARCHITECTURES "75;87" CACHE STRING "CUDA target architectures")
if(USE_CUDA STREQUAL "OFF")
  message(STATUS "${PROJECT_NAME}: CUDA disabled (USE_CUDA=OFF)")
else()
  include(CheckLanguage)
  # Retry a failed probe so installing a toolkit does not require a clean build.
  if(CMAKE_CUDA_COMPILER STREQUAL "NOTFOUND")
    unset(CMAKE_CUDA_COMPILER CACHE)
  endif()
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)
    set(CMAKE_CUDA_EXTENSIONS OFF)
    enable_language(CUDA)
    message(STATUS
      "${PROJECT_NAME}: CUDA enabled (${CMAKE_CUDA_COMPILER_ID} "
      "${CMAKE_CUDA_COMPILER_VERSION}, architectures=${CMAKE_CUDA_ARCHITECTURES})")
  elseif(USE_CUDA STREQUAL "ON")
    message(FATAL_ERROR "${PROJECT_NAME}: USE_CUDA=ON requires a working CUDA compiler")
  else()
    message(STATUS "${PROJECT_NAME}: CUDA compiler unavailable (USE_CUDA=AUTO); using CPU-only configuration")
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(water_cloud_filter STATIC src/water_cloud_filter.cpp)
target_include_directories(water_cloud_filter PUBLIC include)
ament_target_dependencies(water_cloud_filter sensor_msgs)
target_compile_options(water_cloud_filter PRIVATE
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-O3;-ffp-contract=off>
  $<$<COMPILE_LANG_AND_ID:CUDA,NVIDIA>:--fmad=false>
)
if(NOT USE_CUDA STREQUAL "OFF" AND CMAKE_CUDA_COMPILER)
  find_package(CUDAToolkit REQUIRED)
  target_sources(water_cloud_filter PRIVATE src/water_cloud_filter_cuda.cu)
  target_compile_definitions(water_cloud_filter PUBLIC USV_PERCEPTION_USE_CUDA)
  target_include_directories(water_cloud_filter SYSTEM PRIVATE
    ${CUDAToolkit_INCLUDE_DIRS} ${CUDAToolkit_INCLUDE_DIRS}/cccl)
  target_link_libraries(water_cloud_filter CUDA::cudart)
endif()
add_executable(water_cloud_filter_node src/water_cloud_filter_node.cpp)
target_link_libraries(water_cloud_filter_node water_cloud_filter)
ament_target_dependencies(water_cloud_filter_node rclcpp tf2 tf2_ros tf2_geometry_msgs)
add_executable(hull_mask_node src/hull_mask_node.cpp)
target_include_directories(hull_mask_node PRIVATE include)
ament_target_dependencies(hull_mask_node rclcpp sensor_msgs tf2)
add_executable(bench_water_filter src/bench_water_filter.cpp)
target_link_libraries(bench_water_filter water_cloud_filter nlohmann_json::nlohmann_json)
install(TARGETS water_cloud_filter_node hull_mask_node bench_water_filter DESTINATION lib/${PROJECT_NAME})

if(ENABLE_UNITREE_LIDAR)
  if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|x86_64)$")
    message(FATAL_ERROR
      "Unitree L1 SDK is unavailable for ${CMAKE_SYSTEM_PROCESSOR}. Set ENABLE_UNITREE_LIDAR=OFF.")
  endif()
  find_package(std_msgs REQUIRED)
  set(unitree_sdk_dir "${CMAKE_CURRENT_SOURCE_DIR}/third_party/unitree_lidar_sdk")
  add_library(unitree_lidar_sdk STATIC IMPORTED)
  set_target_properties(unitree_lidar_sdk PROPERTIES IMPORTED_LOCATION
    "${unitree_sdk_dir}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_lidar_sdk.a")

  add_library(unitree_lidar_core STATIC src/unitree_lidar_driver.cpp)
  target_include_directories(unitree_lidar_core PUBLIC include)
  target_include_directories(unitree_lidar_core SYSTEM PRIVATE "${unitree_sdk_dir}/include")
  ament_target_dependencies(unitree_lidar_core sensor_msgs)
  target_link_libraries(unitree_lidar_core unitree_lidar_sdk)
  # The driver adapts the bundled v1.0.16 archive's allocation and transport calls.
  target_link_options(unitree_lidar_core INTERFACE
    "LINKER:--wrap=_Znwm"
    "LINKER:--wrap=_ZNK6serial6Serial6isOpenEv"
    "LINKER:--wrap=_ZN6serial6Serial12waitReadableEv"
    "LINKER:--wrap=socket"
  )

  add_executable(unitree_lidar_node src/unitree_lidar_node.cpp)
  target_include_directories(unitree_lidar_node SYSTEM PRIVATE "${unitree_sdk_dir}/include")
  ament_target_dependencies(unitree_lidar_node rclcpp std_msgs)
  target_link_libraries(unitree_lidar_node unitree_lidar_core nlohmann_json::nlohmann_json)
  install(TARGETS unitree_lidar_node DESTINATION lib/${PROJECT_NAME})
  install(FILES "${unitree_sdk_dir}/NOTICE.md" DESTINATION share/${PROJECT_NAME}/unitree_lidar_sdk)
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hull_mask test/test_hull_mask.cpp)
  target_include_directories(test_hull_mask PRIVATE include)
  ament_target_dependencies(test_hull_mask sensor_msgs tf2)
  ament_add_gtest(test_water_cloud_filter test/test_water_cloud_filter.cpp)
  target_link_libraries(test_water_cloud_filter water_cloud_filter)
  ament_target_dependencies(test_water_cloud_filter tf2)
  ament_add_gtest(test_guard_scan test/test_guard_scan.cpp)
  target_link_libraries(test_guard_scan water_cloud_filter)
  if(ENABLE_UNITREE_LIDAR)
    ament_add_gtest(test_unitree_lidar test/test_unitree_lidar.cpp)
    target_include_directories(test_unitree_lidar SYSTEM PRIVATE "${unitree_sdk_dir}/include")
    target_link_libraries(test_unitree_lidar unitree_lidar_core water_cloud_filter)
    ament_target_dependencies(test_unitree_lidar tf2)
  endif()
endif()

ament_package()
