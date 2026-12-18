# Hip roll static compliance test (config/sysid/hiproll_static.yaml, README.md here).
# The git commit is written into every run's meta.json.
execute_process(COMMAND git describe --always --dirty --abbrev=12
                WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
                OUTPUT_VARIABLE HIPROLL_GIT_HASH OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
add_executable(hiproll_static hiproll_static.cpp)
target_link_libraries(hiproll_static PRIVATE motor sensor yaml-cpp)
target_compile_definitions(hiproll_static PRIVATE HIPROLL_GIT_HASH="${HIPROLL_GIT_HASH}")
