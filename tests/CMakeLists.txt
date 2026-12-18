# Host-only unit tests: plain executables (exit code 0 = pass), no hardware, no extra test framework.
#   cd build && cmake .. && make test_safety_frame test_safety_logic && ctest --output-on-failure
add_executable(test_safety_frame test_safety_frame.cpp)
target_link_libraries(test_safety_frame PRIVATE safety_proto)
add_test(NAME safety_frame COMMAND test_safety_frame)

add_executable(test_safety_logic test_safety_logic.cpp)
target_link_libraries(test_safety_logic PRIVATE safety_proto)
add_test(NAME safety_logic COMMAND test_safety_logic)

add_executable(test_i3_arbiter test_i3_arbiter.cpp)
target_include_directories(test_i3_arbiter PRIVATE ${PROJECT_SOURCE_DIR}/ros2/include)
add_test(NAME i3_arbiter COMMAND test_i3_arbiter)
