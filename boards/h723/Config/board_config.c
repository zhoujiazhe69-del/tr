#include "board_config.h"

const Board_Config_t board_config = {
    .name                  = "STM32H723VGT6",
    .can_bus_count         = 3U,
    .remote_uart_available = true, /* UART7, existing circular DMA reception */
    .imu_available         = true, /* SPI2 and the existing BMI088 CS pins */
    .usb_available         = true, /* Existing USB HS CDC configuration */
};
