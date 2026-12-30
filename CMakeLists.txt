cmake_minimum_required(VERSION 3.22)

# One board per build directory. Add a board after its BSP is implemented.
set(BOARD "h723" CACHE STRING "Target board")
set_property(CACHE BOARD PROPERTY STRINGS h723 f407)
if(NOT BOARD MATCHES "^[a-z0-9_]+$" OR
   NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/boards/${BOARD}/board.cmake")
    message(FATAL_ERROR "Board '${BOARD}' is not integrated. Available boards: h723, f407.")
endif()

project(Code LANGUAGES C CXX ASM)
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

option(ARM_REMOTE_TEST "Test the upper mechanisms by radio without driving the chassis" OFF)
if(ARM_REMOTE_TEST)
    if(HC04_TUNING)
        message(FATAL_ERROR "ARM_REMOTE_TEST and HC04_TUNING cannot control the motors together")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ARM_REMOTE_TEST=1)
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${BOARD}-arm-remote.hex
        BYPRODUCTS ${BOARD}-arm-remote.hex
        VERBATIM
    )
endif()

target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx)
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
message(STATUS "Board: ${BOARD}; build type: ${CMAKE_BUILD_TYPE}")
