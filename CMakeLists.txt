cmake_minimum_required(VERSION 3.16)
project(warehouse_fleet_orchestrator LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(WFO_BUILD_PYTHON "Build the pybind11 module" ON)
option(WFO_BUILD_TESTS "Build GoogleTest unit tests" ON)
option(WFO_WERROR "Treat compiler warnings as errors" OFF)

set(WFO_WARNINGS -Wall -Wextra -Wpedantic)
if(WFO_WERROR)
  list(APPEND WFO_WARNINGS -Werror)
endif()

add_library(wfo_core STATIC
  cpp/src/grid.cpp
  cpp/src/conflicts.cpp
  cpp/src/astar.cpp
  cpp/src/cbs.cpp
  cpp/src/pibt.cpp
  cpp/src/lacam.cpp)
target_include_directories(wfo_core PUBLIC cpp/include)
target_compile_options(wfo_core PRIVATE ${WFO_WARNINGS})

add_executable(wfo_cli cpp/src/cli.cpp)
target_link_libraries(wfo_cli PRIVATE wfo_core)
target_compile_options(wfo_cli PRIVATE ${WFO_WARNINGS})

if(WFO_BUILD_PYTHON)
  find_package(Python COMPONENTS Interpreter Development.Module REQUIRED)
  find_package(pybind11 CONFIG REQUIRED)
  pybind11_add_module(_wfo_core cpp/src/bindings.cpp)
  target_link_libraries(_wfo_core PRIVATE wfo_core)
  set_target_properties(_wfo_core PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/python/wfo)
endif()

if(WFO_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(wfo_tests
    cpp/tests/test_grid.cpp
    cpp/tests/test_conflicts.cpp
    cpp/tests/test_cbs.cpp
    cpp/tests/test_pibt.cpp
    cpp/tests/test_lacam.cpp)
  target_link_libraries(wfo_tests PRIVATE wfo_core GTest::gtest GTest::gtest_main)
  target_compile_options(wfo_tests PRIVATE ${WFO_WARNINGS})
  include(GoogleTest)
  gtest_discover_tests(wfo_tests)
  # wfo_cli must reject agent counts it cannot place instead of reading past the free-cell list.
  add_test(NAME cli_rejects_too_many_agents COMMAND wfo_cli cbs 5000)
  add_test(NAME cli_rejects_zero_agents COMMAND wfo_cli cbs 0)
  set_tests_properties(cli_rejects_too_many_agents cli_rejects_zero_agents PROPERTIES PASS_REGULAR_EXPRESSION
                                                                                     "agents must be between")
endif()
