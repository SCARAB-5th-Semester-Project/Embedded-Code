# This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

if(COMMS_TEST)
    # drop the normal app_main, add the test one and the mocks
    list(FILTER app_sources EXCLUDE REGEX "/main\\.c(pp)?$")
    file(GLOB_RECURSE mock_sources ${CMAKE_SOURCE_DIR}/test/Mocks/*.c*)
    list(APPEND app_sources ${CMAKE_SOURCE_DIR}/test/comms_main.cpp ${mock_sources})
endif()

if(COMMS_SIM)
    list(FILTER app_sources EXCLUDE REGEX "/main\\.c(pp)?$")
    file(GLOB_RECURSE mock_sources ${CMAKE_SOURCE_DIR}/test/Mocks/*.c*)
    list(APPEND app_sources ${CMAKE_SOURCE_DIR}/test/comms_main_sim_main.cpp ${mock_sources})
endif()

if(MOCKS_TEST)
    list(FILTER app_sources EXCLUDE REGEX "/main\\.c(pp)?$")
    file(GLOB_RECURSE mock_sources ${CMAKE_SOURCE_DIR}/test/Mocks/*.c*)
    list(APPEND app_sources ${CMAKE_SOURCE_DIR}/test/mocks_main.cpp ${mock_sources})
endif()


idf_component_register(
    SRCS ${app_sources}
    INCLUDE_DIRS "."
    REQUIRES espp__task
)
