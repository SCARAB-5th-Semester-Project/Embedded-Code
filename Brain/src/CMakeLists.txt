FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

# Reused as-is from Drive (I2C bus/device), SbusDecoder (parser/decoder), SportTelemetry (S.Port)
# and DriveLink (messages to the drive, ESP-NOW for now).
set(shared_sources
    ${CMAKE_SOURCE_DIR}/../Drive/src/Physical/I2CBus.cpp
    ${CMAKE_SOURCE_DIR}/../Drive/src/Physical/I2CDevice.cpp
    ${CMAKE_SOURCE_DIR}/../SbusDecoder/src/SbusFrame.cpp
    ${CMAKE_SOURCE_DIR}/../SbusDecoder/src/SbusParser.cpp
    ${CMAKE_SOURCE_DIR}/../SbusDecoder/src/SbusDecoder.cpp
    ${CMAKE_SOURCE_DIR}/../SportTelemetry/src/SportFrame.cpp
    ${CMAKE_SOURCE_DIR}/../SportTelemetry/src/SportSensor.cpp
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/LinkFrame.cpp
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/Mixer.cpp
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/CommandWatch.cpp
    ${CMAKE_SOURCE_DIR}/../DriveLink/src/EspNowTransport.cpp
)

idf_component_register(SRCS ${app_sources} ${shared_sources})
