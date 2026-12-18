cmake_minimum_required(VERSION 3.16)
project(lidarsim VERSION 0.4.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)

add_library(lidarcore STATIC src/scene.cpp src/lidar.cpp src/v2x.cpp src/dataset.cpp)
target_include_directories(lidarcore PUBLIC src)
target_link_libraries(lidarcore PUBLIC Threads::Threads)
# Optimisation level is left to the build type (Release = /O2 or -O2, Debug = none),
# so Debug builds with MSVC's /RTC1 runtime checks do not conflict with /O2.
if(MSVC)
  target_compile_options(lidarcore PUBLIC /W3)
else()
  target_compile_options(lidarcore PUBLIC -Wall -Wextra)
endif()

add_executable(lidarsim src/main.cpp)
target_link_libraries(lidarsim PRIVATE lidarcore)

enable_testing()
add_executable(test_basic tests/test_basic.cpp)
target_link_libraries(test_basic PRIVATE lidarcore)
add_test(NAME basic COMMAND test_basic)
