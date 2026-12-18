# ARTI-H1 joint system identification (config/sysid/ARTI-H1.yaml)
add_executable(sysid sysid.cpp)
target_link_libraries(sysid PRIVATE motor yaml-cpp)
