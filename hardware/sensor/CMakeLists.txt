find_package(yaml-cpp REQUIRED)

# Vendored Xsens SDK (third_party/xspublic), built in its own tree with its Makefiles
set(XSPUBLIC_DIR ${PROJECT_SOURCE_DIR}/third_party/xspublic)

# -fPIC: the static Xsens libraries end up in the ROS 2 component libraries (shared). The Makefiles append to these
# variables. A tree built before this change needs one "make clean" in third_party/xspublic.
add_custom_target(xspublic_build
    COMMAND ${CMAKE_COMMAND} -E env "CFLAGS=-fPIC" "CXXFLAGS=-fPIC" make
    WORKING_DIRECTORY ${XSPUBLIC_DIR}
)

add_library(sensor
    src/sensor_manager.cpp
    src/imu/xsens_mti.cpp
    src/imu/iahrs.cpp
)

add_dependencies(sensor xspublic_build)

target_include_directories(sensor
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${XSPUBLIC_DIR}
)

target_link_libraries(sensor
    PUBLIC
        yaml-cpp

        ${XSPUBLIC_DIR}/xscontroller/libxscontroller.a
        ${XSPUBLIC_DIR}/xscommon/libxscommon.a
        ${XSPUBLIC_DIR}/xstypes/libxstypes.a

        pthread
        dl
)