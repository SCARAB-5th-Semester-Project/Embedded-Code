FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

# Reused as-is from Drive (I2C bus/device) and SbusDecoder (parser/decoder).
set(shared_sources
    ${CMAKE_SOURCE_DIR}/../Drive/src/Physical/I2CBus.cpp
    ${CMAKE_SOURCE_DIR}/../Drive/src/Physical/I2CDevice.cpp
    ${CMAKE_SOURCE_DIR}/../SbusDecoder/src/SbusFrame.cpp
    ${CMAKE_SOURCE_DIR}/../SbusDecoder/src/SbusParser.cpp
    ${CMAKE_SOURCE_DIR}/../SbusDecoder/src/SbusDecoder.cpp
    ${CMAKE_SOURCE_DIR}/../lib/NmeaParser/src/NmeaParser.cpp
)

idf_component_register(SRCS ${app_sources} ${shared_sources})
