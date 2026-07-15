cmake_minimum_required(VERSION 3.16)
project(robotics_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(CTest)

set(GTEST_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
add_subdirectory("${GTEST_ROOT}" "${CMAKE_BINARY_DIR}/googletest_build")

add_library(robotics_core
    src/pid_controller.cpp
    src/thread_pool.cpp
    src/closest_pair.cpp
    src/moving_tables.cpp
    src/count_queues.cpp
)

target_include_directories(robotics_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(robotics_core PUBLIC cxx_std_17)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
