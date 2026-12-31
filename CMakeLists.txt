cmake_minimum_required(VERSION 3.22)

# One board per build directory. Add a board after its BSP is implemented.
set(BOARD "h723" CACHE STRING "Target board")
set_property(CACHE BOARD PROPERTY STRINGS h723 f407)
if(NOT BOARD MATCHES "^[a-z0-9_]+$" OR
   NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/boards/${BOARD}/board.cmake")
    message(FATAL_ERROR "Board '${BOARD}' is not integrated. Available boards: h723, f407.")
endif()

project(Code LANGUAGES C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

add_executable(${CMAKE_PROJECT_NAME})
include(boards/${BOARD}/board.cmake)
add_subdirectory(boards/${BOARD}/FreeRTOS)
add_subdirectory(BSP)
add_subdirectory(User)

option(ARM_BOX_AUTO_TEST "Run one ground box pickup at power-on" OFF)
option(ARM_DM_ON_CAN1 "Route arm DM motors to CAN1 and DJI motors to CAN2" OFF)
option(ARM_REMOTE_TEST "Test the upper mechanisms by radio without driving the chassis" OFF)
option(ARM_SKY_BARE_TEST "Run the sky pickup test from the bare-metal main loop" OFF)
option(F407_PUMP_TEST "Run the PF0-PF3 pump test on F407" OFF)

set(firmware_mode "整机遥控")
if(ARM_SKY_BARE_TEST)
    if(F407_PUMP_TEST OR ARM_BOX_AUTO_TEST OR ARM_REMOTE_TEST OR HC04_TUNING)
        message(FATAL_ERROR "ARM_SKY_BARE_TEST requires exclusive motor control")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ARM_SKY_BARE_TEST=1)
    set(firmware_mode "天空取块上电测试")
elseif(F407_PUMP_TEST)
    if(NOT BOARD STREQUAL "f407" OR ARM_BOX_AUTO_TEST OR ARM_REMOTE_TEST OR HC04_TUNING)
        message(FATAL_ERROR "F407_PUMP_TEST requires the F407 pump-only configuration")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE F407_PUMP_TEST=1)
    set(firmware_mode "气泵上电测试（PF0–PF3）")
elseif(HC04_TUNING)
    set(firmware_mode "HC04 电机调参")
elseif(BOARD STREQUAL "f407" AND NOT (ARM_BOX_AUTO_TEST OR ARM_REMOTE_TEST OR HC04_TUNING))
    set(F407_GROUND_PICKUP ON)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE F407_GROUND_PICKUP=1)
    set(firmware_mode "大地夹箱循环（达妙 CAN1）")
endif()
if(ARM_DM_ON_CAN1 OR F407_GROUND_PICKUP)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ARM_DM_ON_CAN1=1)
endif()
if(ARM_BOX_AUTO_TEST)
    if(ARM_REMOTE_TEST OR HC04_TUNING)
        message(FATAL_ERROR "ARM_BOX_AUTO_TEST requires exclusive motor control")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ARM_BOX_AUTO_TEST=1)
    if(ARM_DM_ON_CAN1)
        set(firmware_mode "大地夹箱自动测试（达妙 CAN1）")
    else()
        set(firmware_mode "大地夹箱自动测试（达妙 CAN2）")
    endif()
endif()
if(ARM_REMOTE_TEST)
    if(HC04_TUNING)
        message(FATAL_ERROR "ARM_REMOTE_TEST and HC04_TUNING cannot control the motors together")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ARM_REMOTE_TEST=1)
    set(firmware_mode "机械臂遥控")
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${BOARD}-arm-remote.hex
        BYPRODUCTS ${BOARD}-arm-remote.hex
        VERBATIM
    )
endif()
set(FIRMWARE_MODE "${firmware_mode}" CACHE INTERNAL "Firmware behavior reported by flash.py")

target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx)
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

add_custom_target(serial-hex
    COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" "${CMAKE_CURRENT_BINARY_DIR}/serial-flash.hex"
    BYPRODUCTS "${CMAKE_CURRENT_BINARY_DIR}/serial-flash.hex"
    DEPENDS ${CMAKE_PROJECT_NAME}
    VERBATIM
)

message(STATUS "Board: ${BOARD}; build type: ${CMAKE_BUILD_TYPE}")
