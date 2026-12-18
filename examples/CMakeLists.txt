add_executable(example_unitree src/hardware/motor/example_unitree.cpp)
target_link_libraries(example_unitree PRIVATE motor)

add_executable(example_cubemars src/hardware/motor/example_cubemars.cpp)
target_link_libraries(example_cubemars PRIVATE motor)

add_executable(example_dynamixel src/hardware/motor/example_dynamixel.cpp)
target_link_libraries(example_dynamixel PRIVATE motor)

add_executable(example_multi_drivers src/hardware/motor/example_multi_drivers.cpp)
target_link_libraries(example_multi_drivers PRIVATE motor)

add_executable(example_action src/hardware/motor/example_action.cpp)
target_link_libraries(example_action PRIVATE motor yaml-cpp)

# Motor command-timeout test (tools/comm_timeout/README.md)
add_executable(example_comm_timeout src/hardware/motor/example_comm_timeout.cpp)
target_link_libraries(example_comm_timeout PRIVATE motor yaml-cpp)

add_executable(example_xsens src/hardware/sensor/example_xsens.cpp)
target_link_libraries(example_xsens PRIVATE sensor)

add_executable(example_imu src/hardware/sensor/example_imu.cpp)
target_link_libraries(example_imu PRIVATE sensor)

add_executable(example_dualsense src/hardware/joy/example_dualsense.cpp)
target_link_libraries(example_dualsense PRIVATE joy)

add_executable(example_f710 src/hardware/joy/example_f710.cpp)
target_link_libraries(example_f710 PRIVATE joy)

add_executable(example_sysid src/hardware/motor/example_sysid.cpp)
target_link_libraries(example_sysid PRIVATE motor yaml-cpp)

# Hip roll static compliance test (config/sysid/hiproll_static.yaml, tools/hiproll_static/README.md).
# The git commit is written into every run's meta.json.
execute_process(COMMAND git describe --always --dirty --abbrev=12
                WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
                OUTPUT_VARIABLE HIPROLL_GIT_HASH OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
add_executable(example_hiproll_static src/hardware/motor/example_hiproll_static.cpp)
target_link_libraries(example_hiproll_static PRIVATE motor sensor yaml-cpp)
target_compile_definitions(example_hiproll_static PRIVATE HIPROLL_GIT_HASH="${HIPROLL_GIT_HASH}")
