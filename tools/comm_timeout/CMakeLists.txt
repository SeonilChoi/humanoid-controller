# Motor command-timeout test: what a motor does when commands stop
add_executable(comm_timeout comm_timeout.cpp)
target_link_libraries(comm_timeout PRIVATE motor yaml-cpp)
