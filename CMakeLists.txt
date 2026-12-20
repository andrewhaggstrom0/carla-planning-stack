cmake_minimum_required(VERSION 3.22)
project(carla_plan LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(Eigen3 3.4 REQUIRED NO_MODULE)

# ---- OSQP (QP solver for MPC), fetched and built from source ----------------
set(CMAKE_POSITION_INDEPENDENT_CODE ON)   # static libs get linked into the Python .so
include(FetchContent)
set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_DEMO_EXE OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_UNITTESTS OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_PRINTING OFF CACHE BOOL "" FORCE)
FetchContent_Declare(osqp
  GIT_REPOSITORY https://github.com/osqp/osqp.git
  GIT_TAG v1.0.0
  GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(osqp)

# ---- Core library ----------------------------------------------------------
add_library(carla_plan_core STATIC
  cpp/src/geometry.cpp
  cpp/src/spline.cpp
  cpp/src/reference_path.cpp
  cpp/src/path_smoothing.cpp
  cpp/src/speed_profile.cpp
  cpp/src/control.cpp
  cpp/src/mpc.cpp
  cpp/src/polynomial.cpp
  cpp/src/frenet_planner.cpp
  cpp/src/trajectory_selection.cpp
    cpp/src/prediction.cpp
    cpp/src/collision.cpp
    cpp/src/idm.cpp
)
target_include_directories(carla_plan_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp/include)
target_link_libraries(carla_plan_core PUBLIC Eigen3::Eigen osqpstatic)
target_compile_options(carla_plan_core PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(carla_plan_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---- Unit tests: one executable per file in this list ----------------------
enable_testing()
find_package(GTest REQUIRED)
include(GoogleTest)

set(CARLA_PLAN_TESTS
  test_geometry
  test_spline
  test_reference_path
  test_path_smoothing
  test_speed_profile
  test_control
  test_osqp
  test_mpc
  test_polynomial
  test_frenet_planner
  test_trajectory_selection
    test_prediction
    test_collision
    test_corridor test_idm
)
foreach(t IN LISTS CARLA_PLAN_TESTS)
  add_executable(${t} cpp/tests/${t}.cpp)
  target_link_libraries(${t} PRIVATE carla_plan_core GTest::gtest_main)
  gtest_discover_tests(${t})
endforeach()

# ---- Python bindings -------------------------------------------------------
find_package(Python 3.10 COMPONENTS Interpreter Development.Module REQUIRED)
find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(_core cpp/bindings/module.cpp)
target_link_libraries(_core PRIVATE carla_plan_core)
set_target_properties(_core PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/python/carla_plan)
