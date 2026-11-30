cmake_minimum_required(VERSION 3.22)
project(usv_mppi_cuda LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wall>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wextra>
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-Wpedantic>
)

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
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(mppi_solver STATIC src/mppi_solver_cpu.cpp)
set_target_properties(mppi_solver PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mppi_solver PUBLIC include)
target_compile_options(mppi_solver PRIVATE
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-O3;-ffp-contract=off>
  $<$<COMPILE_LANG_AND_ID:CUDA,NVIDIA>:--fmad=false>
)
if(NOT USE_CUDA STREQUAL "OFF" AND CMAKE_CUDA_COMPILER)
  find_package(CUDAToolkit REQUIRED)
  target_sources(mppi_solver PRIVATE src/mppi_kernels.cu)
  target_compile_definitions(mppi_solver PUBLIC USV_MPPI_USE_CUDA)
  target_include_directories(mppi_solver SYSTEM PRIVATE ${CUDAToolkit_INCLUDE_DIRS})
  target_link_libraries(mppi_solver PRIVATE CUDA::cudart)
endif()

add_library(usv_mppi_controller SHARED src/mppi_controller.cpp)
target_link_libraries(usv_mppi_controller mppi_solver nlohmann_json::nlohmann_json)
ament_target_dependencies(usv_mppi_controller rclcpp rclcpp_lifecycle nav2_core
  nav2_costmap_2d nav2_util pluginlib geometry_msgs nav_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core usv_mppi_controller.xml)
install(TARGETS usv_mppi_controller LIBRARY DESTINATION lib)

add_executable(bench_mppi_cuda src/bench_mppi_cuda.cpp)
target_link_libraries(bench_mppi_cuda mppi_solver nlohmann_json::nlohmann_json)
install(TARGETS bench_mppi_cuda DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  ament_add_gtest(test_mppi_solver test/test_mppi_solver.cpp)
  target_link_libraries(test_mppi_solver mppi_solver)
  target_compile_options(test_mppi_solver PRIVATE -ffp-contract=off)
  ament_target_dependencies(test_mppi_solver rclcpp rclcpp_lifecycle nav2_core
    nav2_costmap_2d pluginlib geometry_msgs nav_msgs tf2 tf2_ros lifecycle_msgs)
endif()

ament_package()
