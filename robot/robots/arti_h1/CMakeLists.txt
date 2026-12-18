# ARTI-H1 robot class (included from robot/CMakeLists.txt). Its ROS 2 nodes and launch file are in ros2/arti_h1/,
# its configs in config/robot/ARTI-H1/.
add_library(arti_h1
    src/arti_h1.cpp
    src/observation.cpp
    src/mode.cpp
    src/servo.cpp
    src/safety.cpp
    src/homing.cpp
    src/logging.cpp
)

target_include_directories(arti_h1 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(arti_h1 PUBLIC
    robot
    safety
)

# Host-only parity test of the Olaf observation / action numerics (arti_h1/olaf_math.hpp) against fixtures recorded
# from the training env (tests/gen_olaf_parity_fixture.py, run on the Isaac machine). Header-only: Eigen only.
if(HUMANOID_CONTROLLER_TESTS)
    add_executable(test_olaf_parity tests/test_olaf_parity.cpp)
    target_include_directories(test_olaf_parity PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/tests)
    target_link_libraries(test_olaf_parity PRIVATE Eigen3::Eigen)
    file(GLOB OLAF_PARITY_FIXTURES ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/olaf_parity_*.txt)
    if(OLAF_PARITY_FIXTURES)
        foreach(fixture ${OLAF_PARITY_FIXTURES})
            get_filename_component(fixture_name ${fixture} NAME_WE)
            add_test(NAME ${fixture_name} COMMAND test_olaf_parity ${fixture})
        endforeach()
    else()
        message(STATUS "arti_h1: no Olaf parity fixture in tests/fixtures (see tests/gen_olaf_parity_fixture.py); "
                       "test_olaf_parity is built but not registered")
    endif()
endif()
