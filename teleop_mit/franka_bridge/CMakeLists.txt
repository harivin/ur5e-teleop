# Standalone build (not a colcon package). Point Franka_DIR at a libfranka build that matches the
# robot (Panda with system 4.x: libfranka 0.9.2):
#   cmake -S . -B build -DFranka_DIR=$HOME/libfranka/build && cmake --build build
cmake_minimum_required(VERSION 3.10)
project(franka_bridge CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Franka REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

add_executable(franka_bridge franka_bridge.cpp)
target_link_libraries(franka_bridge Franka::Franka Eigen3::Eigen Threads::Threads)
