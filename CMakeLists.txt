cmake_minimum_required(VERSION 3.16)
project(humanoid_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The static hardware libraries are linked into the ROS 2 component libraries (shared); keep the link paths
# (onnxruntime in ~/.local/lib, pinocchio in /opt/openrobots) in the installed libraries.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)

list(PREPEND CMAKE_PREFIX_PATH "/opt/openrobots")

find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)

# Host-only unit tests (no hardware, no ROS): ctest in the build directory, or colcon test. Shared tests are in
# tests/, a robot's own tests in robot/robots/<robot>/.
option(HUMANOID_CONTROLLER_TESTS "Build the host-only unit tests" ON)
if(HUMANOID_CONTROLLER_TESTS)
    enable_testing()
endif()

# Top-level dependencies of a robot (find_package that its hardware or robot directories need, visible everywhere):
# robot/robots/<robot>/dependencies.cmake, on the generation branches.
file(GLOB HUMANOID_CONTROLLER_ROBOT_DEPENDENCIES ${CMAKE_CURRENT_SOURCE_DIR}/robot/robots/*/dependencies.cmake)
foreach(robot_dependencies ${HUMANOID_CONTROLLER_ROBOT_DEPENDENCIES})
    include(${robot_dependencies})
endforeach()

# Nothing below names a robot: hardware/, robot/robots/, tools/ and ros2/ pick up the directories a generation
# branch adds (each with its own cmake file), so main and the generation branches share these lines.
add_subdirectory(hardware)
add_subdirectory(robot)
add_subdirectory(examples)
add_subdirectory(tools)
if(HUMANOID_CONTROLLER_TESTS)
    add_subdirectory(tests)
endif()

# ROS 2 package (ros2/ros2.cmake): built when ROS 2 is sourced (colcon build). A plain cmake build without ROS 2
# builds the libraries, the examples, the bench tools and the host tests.
option(HUMANOID_CONTROLLER_ROS2 "Build the ROS 2 nodes when ament_cmake is found" ON)
find_package(ament_cmake QUIET)
if(HUMANOID_CONTROLLER_ROS2 AND ament_cmake_FOUND)
    include(ros2/ros2.cmake)
endif()
