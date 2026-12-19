#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
#include <stdbool.h>
#include <stdint.h>

/* Features actually configured in CubeMX and implemented by the BSP. */
typedef struct
{
    const char *name;
    uint8_t can_bus_count;
    bool remote_uart_available;
    bool imu_available;
    bool usb_available;
} Board_Config_t;
extern const Board_Config_t board_config;
#endif
