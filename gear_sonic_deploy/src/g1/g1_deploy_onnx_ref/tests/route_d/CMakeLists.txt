# Standalone build of the route-(d) equivalence harness (AORA BUG-125).
# Header-only against the deploy's input interfaces, so it needs ROS 2 Humble,
# msgpack, libzmq and Eigen -- not CUDA, TensorRT or the robot SDK. Build and run
# it inside the deploy image with `--network none` (see run_in_docker.sh).
cmake_minimum_required(VERSION 3.16)
project(route_d_equivalence CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# The deploy binary's own flags (gear_sonic_deploy/CMakeLists.txt): -ffast-math
# licenses reassociation, so the arithmetic under test must be compiled the same way.
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -ffast-math")
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_library(ZMQ_LIBRARY zmq REQUIRED)
set(DEPLOY_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
add_executable(route_d_equivalence route_d_equivalence.cpp)
target_include_directories(route_d_equivalence PRIVATE
  ${DEPLOY_ROOT}/include ${EIGEN3_INCLUDE_DIR})
target_compile_definitions(route_d_equivalence PRIVATE HAS_ROS2=1)
target_link_libraries(route_d_equivalence ${ZMQ_LIBRARY} pthread)
ament_target_dependencies(route_d_equivalence rclcpp std_msgs)
