cmake_minimum_required(VERSION 3.16)
project(usv_nmpc_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

# Probe acados in the required order: env ACADOS_SOURCE_DIR -> /opt/acados -> $HOME/acados.
set(_acados_candidates "")
if(DEFINED ENV{ACADOS_SOURCE_DIR} AND NOT "$ENV{ACADOS_SOURCE_DIR}" STREQUAL "")
  list(APPEND _acados_candidates "$ENV{ACADOS_SOURCE_DIR}")
endif()
list(APPEND _acados_candidates "/opt/acados")
if(DEFINED ENV{HOME} AND NOT "$ENV{HOME}" STREQUAL "")
  list(APPEND _acados_candidates "$ENV{HOME}/acados")
endif()

set(ACADOS_SOURCE_DIR "")
foreach(_cand IN LISTS _acados_candidates)
  if(EXISTS "${_cand}/include/acados_c/ocp_nlp_interface.h" AND
     EXISTS "${_cand}/lib/libacados.so")
    set(ACADOS_SOURCE_DIR "${_cand}")
    break()
  endif()
endforeach()
if(ACADOS_SOURCE_DIR STREQUAL "")
  message(FATAL_ERROR "acados not found; checked ENV{ACADOS_SOURCE_DIR}, /opt/acados, $ENV{HOME}/acados")
endif()
set(ACADOS_INC_DIR "${ACADOS_SOURCE_DIR}/include")
set(ACADOS_LIB_DIR "${ACADOS_SOURCE_DIR}/lib")

message(STATUS "usv_nmpc_controller: using acados at ${ACADOS_SOURCE_DIR}")

# Vendored acados generated C code: private, stripped of warnings, PIC for static linking.
file(GLOB_RECURSE USV_NMPC_ACADOS_GEN_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/dynamic/*.c")
add_library(usv_nmpc_acados_codegen STATIC ${USV_NMPC_ACADOS_GEN_SOURCES})
set_target_properties(usv_nmpc_acados_codegen PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(usv_nmpc_acados_codegen PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/dynamic"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/dynamic/usv_dyn_nmpc_model"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/dynamic/usv_dyn_nmpc_cost"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/dynamic/usv_dyn_nmpc_constraints"
  "${ACADOS_INC_DIR}"
  "${ACADOS_INC_DIR}/blasfeo/include"
  "${ACADOS_INC_DIR}/hpipm/include"
)
target_compile_options(usv_nmpc_acados_codegen PRIVATE -w)

add_library(usv_nmpc_core STATIC
  src/usv_model_dynamic.cpp
  src/p1_input_core.cpp
  src/acados_dynamic_backend.cpp
  src/ppo_v10_3_policy.cpp
  src/nmpc_core.cpp
)
set_target_properties(usv_nmpc_core PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  BUILD_RPATH "${ACADOS_LIB_DIR}"
  INSTALL_RPATH "${ACADOS_LIB_DIR}"
)
target_include_directories(usv_nmpc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE
    "${ACADOS_INC_DIR}"
    "${ACADOS_INC_DIR}/blasfeo/include"
    "${ACADOS_INC_DIR}/hpipm/include"
)
target_compile_features(usv_nmpc_core PUBLIC cxx_std_17)
target_compile_options(usv_nmpc_core PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(usv_nmpc_core PUBLIC
  Eigen3::Eigen
  "${ACADOS_LIB_DIR}/libacados.so"
  "${ACADOS_LIB_DIR}/libhpipm.so"
  "${ACADOS_LIB_DIR}/libblasfeo.so"
)
target_link_libraries(usv_nmpc_core PRIVATE usv_nmpc_acados_codegen)
target_link_options(usv_nmpc_core PUBLIC
  "LINKER:-rpath-link,${ACADOS_LIB_DIR}"
)

set(CMAKE_BUILD_RPATH "${ACADOS_LIB_DIR}")
set(CMAKE_INSTALL_RPATH "${ACADOS_LIB_DIR}")
add_link_options("LINKER:-rpath-link,${ACADOS_LIB_DIR}")

add_executable(bench_nmpc src/bench_nmpc.cpp)
target_compile_options(bench_nmpc PRIVATE -Wall -Wextra -Wpedantic)
target_link_options(bench_nmpc PRIVATE "LINKER:--no-as-needed")
target_link_libraries(bench_nmpc PRIVATE
  usv_nmpc_core
  "${ACADOS_LIB_DIR}/libacados.so"
  "${ACADOS_LIB_DIR}/libhpipm.so"
  "${ACADOS_LIB_DIR}/libblasfeo.so"
)
set_target_properties(bench_nmpc PROPERTIES
  BUILD_RPATH "${ACADOS_LIB_DIR}"
  INSTALL_RPATH "${ACADOS_LIB_DIR}"
)
install(TARGETS bench_nmpc RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_nmpc_core test/test_nmpc_core.cpp)
  target_compile_options(test_nmpc_core PRIVATE -Wall -Wextra -Wpedantic)
  target_link_options(test_nmpc_core PRIVATE "LINKER:--no-as-needed")
  target_link_libraries(test_nmpc_core
    usv_nmpc_core
    "${ACADOS_LIB_DIR}/libacados.so"
    "${ACADOS_LIB_DIR}/libhpipm.so"
    "${ACADOS_LIB_DIR}/libblasfeo.so"
  )
  set_target_properties(test_nmpc_core PROPERTIES
    BUILD_RPATH "${ACADOS_LIB_DIR}"
    INSTALL_RPATH "${ACADOS_LIB_DIR}"
  )
endif()

ament_package()
