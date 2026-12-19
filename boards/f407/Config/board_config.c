#include "board_config.h"

const Board_Config_t board_config =
{
    .name                  = "STM32F407ZGT6",
    .can_bus_count         = 2U,
    .remote_uart_available = true,                             //USART2，400000，循环DMA
    .imu_available         = false,                            //尚未配置SPI和BMI088片选
    .usb_available         = false,                            //尚未配置USB CDC
};
