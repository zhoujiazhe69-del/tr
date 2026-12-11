target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Alogorithm/pid.c

    Application/freertos_start.c

    BSP/bsp_can.c

    Config/board_config.c

    Control/Arm/Arm_control.c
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

    ../test/chassis/wheel_test.c

    ../vofa+/vofa.cpp
    ../vofa+/vofa_demo.cpp
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Config
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Arm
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
