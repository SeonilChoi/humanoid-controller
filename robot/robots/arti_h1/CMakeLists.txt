# ARTI-H1 robot class (included from robot/CMakeLists.txt). Its ROS 2 nodes and launch file are in ros2/arti_h1/,
# its configs in config/robot/ARTI-H1/.
add_library(arti_h1 src/arti_h1.cpp)

target_include_directories(arti_h1 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(arti_h1 PUBLIC
    robot
    safety
)
