# ONNX policy runner (robot/controllers/onnx_policy.hpp)
add_library(onnx_policy src/controllers/onnx_policy.cpp)

target_include_directories(onnx_policy PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
    HINTS $ENV{HOME}/.local/include
)
find_library(ONNXRUNTIME_LIB onnxruntime
    HINTS $ENV{HOME}/.local/lib
)

target_include_directories(onnx_policy PUBLIC ${ONNXRUNTIME_INCLUDE_DIR})

target_link_libraries(onnx_policy PUBLIC yaml-cpp ${ONNXRUNTIME_LIB})

target_compile_features(onnx_policy PUBLIC cxx_std_17)

# Shared robot core (robot/core: Robot, robot_io, kinematics, controller interface)
add_library(robot INTERFACE)

target_include_directories(robot INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(robot INTERFACE
    motor
    sensor
    joy
    onnx_policy
    yaml-cpp
    Eigen3::Eigen
    pinocchio::pinocchio
)

# Robot-specific code: one directory per robot, robots/<robot>/ with its own CMakeLists.txt (its library, tests and
# ROS 2 parts). These directories live on the generation branches (arti-h1, arti-h2, arti-h3); main has none.
file(GLOB robot_dirs LIST_DIRECTORIES true RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/robots/*)
foreach(robot_dir ${robot_dirs})
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${robot_dir}/CMakeLists.txt)
        add_subdirectory(${robot_dir})
    endif()
endforeach()
