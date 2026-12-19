# H723 hardware sources and settings, selected by the root CMake project.
set(BOARD_DIR "${CMAKE_CURRENT_LIST_DIR}")
set(BOARD_FREERTOS_PORT "ARM_CM7/r0p1")

add_subdirectory(${BOARD_DIR}/cmake/stm32cubemx boards/h723/stm32cubemx)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${BOARD_DIR}/Config/board_config.c
    ${BOARD_DIR}/bsp/bsp_can_port.c
    ${BOARD_DIR}/bsp/bsp_uart_port.c
    ${BOARD_DIR}/bsp/bsp_spi_port.c
    ${BOARD_DIR}/bsp/bsp_suction_port.c
    ${BOARD_DIR}/bsp/bsp_usb_port.c
    ${BOARD_DIR}/bsp/bsp_time_port.c
    ${BOARD_DIR}/bsp/bsp_tick_port.c
)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_BOARD_H723=1)
