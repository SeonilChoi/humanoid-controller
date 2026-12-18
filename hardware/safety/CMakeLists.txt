# ESP32 safety link (host side). safety_proto: the frame codec (humanoid-interfaces safety_frame/, shared with the
# firmware) plus the pure host rules (header only); no I/O, so the PC tests link it alone. safety: the serial thread
# (Linux termios).
if(TARGET humanoid_interfaces::safety_frame)
    set(SAFETY_FRAME_TARGET humanoid_interfaces::safety_frame)
else()
    # Plain build without the ROS 2 workspace: build the codec from a humanoid-interfaces checkout (arti-h1).
    set(HUMANOID_INTERFACES_DIR "${PROJECT_SOURCE_DIR}/../humanoid-interfaces" CACHE PATH
        "humanoid-interfaces checkout (arti-h1), used when humanoid_interfaces::safety_frame is not found")
    if(NOT EXISTS "${HUMANOID_INTERFACES_DIR}/safety_frame/frame.c")
        message(FATAL_ERROR "safety_frame not found: build humanoid_interfaces (arti-h1) in the colcon workspace and "
            "source it, or set -DHUMANOID_INTERFACES_DIR=<humanoid-interfaces checkout>")
    endif()
    add_library(safety_frame STATIC ${HUMANOID_INTERFACES_DIR}/safety_frame/frame.c)
    target_include_directories(safety_frame
        PUBLIC ${HUMANOID_INTERFACES_DIR}
        PRIVATE ${HUMANOID_INTERFACES_DIR}/safety_frame)  # frame.c includes "frame.h"
    set(SAFETY_FRAME_TARGET safety_frame)
endif()

add_library(safety_proto INTERFACE)

target_include_directories(safety_proto INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(safety_proto INTERFACE ${SAFETY_FRAME_TARGET})

target_compile_features(safety_proto INTERFACE cxx_std_17)

add_library(safety src/safety_link.cpp)

target_link_libraries(safety
    PUBLIC
        safety_proto
        yaml-cpp
        Threads::Threads
)

target_compile_features(safety PUBLIC cxx_std_17)
