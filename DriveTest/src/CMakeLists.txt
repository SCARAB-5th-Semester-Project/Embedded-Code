FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

# The messages library, shared with the Brain.
set(shared_sources
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/LinkFrame.cpp
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/Mixer.cpp
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/CommandWatch.cpp
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/EspNowTransport.cpp
)

idf_component_register(SRCS ${app_sources} ${shared_sources})
