cmake_minimum_required(VERSION 3.22)
project(carla_plan LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # for VS Code / clangd IntelliSense

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)  # optimized but still debuggable
endif()

find_package(Eigen3 3.4 REQUIRED NO_MODULE)

# ---- Core library: all planning/control logic lives here -------------------
add_library(carla_plan_core STATIC
  cpp/src/geometry.cpp
)
target_include_directories(carla_plan_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp/include)
target_link_libraries(carla_plan_core PUBLIC Eigen3::Eigen)
target_compile_options(carla_plan_core PRIVATE -Wall -Wextra -Wpedantic)
# Static lib gets linked into the Python .so, so it must be position independent
set_target_properties(carla_plan_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---- Unit tests (no CARLA needed) -----------------------------------------
enable_testing()
find_package(GTest REQUIRED)
include(GoogleTest)

add_executable(test_geometry cpp/tests/test_geometry.cpp)
target_link_libraries(test_geometry PRIVATE carla_plan_core GTest::gtest_main)
gtest_discover_tests(test_geometry)

# ---- Python bindings ------------------------------------------------------
find_package(Python 3.10 COMPONENTS Interpreter Development.Module REQUIRED)
find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(_core cpp/bindings/module.cpp)
target_link_libraries(_core PRIVATE carla_plan_core)
# Drop the built .so straight into the Python package so `import carla_plan` finds it
set_target_properties(_core PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/python/carla_plan)
