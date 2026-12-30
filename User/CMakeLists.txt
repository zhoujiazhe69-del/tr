target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Alogorithm/pid.c

    Application/freertos_start.c

    Control/Chassis/chassis_control.c

    Device/IMU/bmi088.c
    Device/IMU/mahony_ahrs.c
    Device/IMU/imu_attitude.c
    Device/Motor/dji_motor.c
    Device/Motor/dm_motor.c
    Device/Remote/remote_control.c
    Device/Remote/remote_revice.c
    Device/USB/usb_debug.c

    Lib/qmath.c

    test/arm_dm.c
    test/Arm_control.c
    test/lift.c
    test/test.c
    test/remote.c

    ../test/chassis/wheel_test.c

    ../vofa+/vofa.cpp
    ../vofa+/vofa_demo.cpp
)

option(HC04_TUNING "Run the HC04 motor tuning program on F407" OFF)
if(BOARD STREQUAL "f407")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE test/hc04.c)
    if(HC04_TUNING)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE HC04_TUNING=1)
    endif()
elseif(HC04_TUNING)
    message(FATAL_ERROR "HC04_TUNING requires BOARD=f407")
endif()

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Chassis
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Remote
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/USB
    ${CMAKE_CURRENT_SOURCE_DIR}/Application
    ${CMAKE_CURRENT_SOURCE_DIR}/Alogorithm
    ${CMAKE_CURRENT_SOURCE_DIR}/Lib
    ${CMAKE_CURRENT_SOURCE_DIR}/BSP 
    ${CMAKE_CURRENT_SOURCE_DIR}/../test/chassis
    ${CMAKE_CURRENT_SOURCE_DIR}/../vofa+
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    freertos_kernel
    m
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -u _printf_float
)
