# Replays a logged action sequence on the motors (12 leg joints in policy order)
add_executable(action action.cpp)
target_link_libraries(action PRIVATE motor yaml-cpp)
