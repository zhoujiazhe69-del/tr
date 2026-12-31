#ifndef BSP_UART_H
#define BSP_UART_H
#include <stdint.h>
#include "bsp_types.h"

typedef enum
{
    BSP_UART_REMOTE,
    BSP_UART_DEBUG,
    BSP_UART_IMU
} BSP_UART_Id;
/* Runs in the existing RX interrupt. NULL/0 signals a receive error. */
typedef void (*BSP_UART_RxCallback)(const uint8_t *data, uint16_t length);
BSP_Status BSP_UART_StartReceive(BSP_UART_Id id, BSP_UART_RxCallback callback);
#endif
