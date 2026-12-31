#ifndef BSP_SPI_H
#define BSP_SPI_H
#include <stdbool.h>
#include <stdint.h>
#include "bsp_types.h"

typedef enum
{
    BSP_SPI_IMU_ACCEL,
    BSP_SPI_IMU_GYRO
} BSP_SPI_Device;
BSP_Status BSP_SPI_Select(BSP_SPI_Device device, bool selected);
BSP_Status BSP_SPI_TransferByte(uint8_t transmit, uint8_t *receive, uint32_t timeout_ms);
#endif
