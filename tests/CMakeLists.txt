# Host-only unit tests: plain executables (exit code 0 = pass), no hardware, no extra test framework.
#   cd build && cmake .. && make && ctest --output-on-failure
# Shared tests are here; a robot adds its own from its directory (robot/robots/<robot>/), with tests/check.hpp.
add_executable(test_i3_arbiter test_i3_arbiter.cpp)
target_include_directories(test_i3_arbiter PRIVATE ${PROJECT_SOURCE_DIR}/ros2/include)
add_test(NAME i3_arbiter COMMAND test_i3_arbiter)
