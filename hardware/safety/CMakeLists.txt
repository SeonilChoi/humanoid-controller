# ESP32 safety link (host side). safety_proto: the frame codec copied from the firmware plus the pure host rules
# (header only); no I/O, so the PC tests link it alone. safety: the serial thread (Linux termios).
add_library(safety_proto src/proto/frame.c)

target_include_directories(safety_proto
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE
        # frame.c is kept byte-identical to the firmware copy and includes "frame.h"
        ${CMAKE_CURRENT_SOURCE_DIR}/include/safety/proto
)

target_compile_features(safety_proto PUBLIC cxx_std_17)

add_library(safety src/safety_link.cpp)

target_link_libraries(safety
    PUBLIC
        safety_proto
        yaml-cpp
        Threads::Threads
)

target_compile_features(safety PUBLIC cxx_std_17)
