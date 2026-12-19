#include "bsp_spi.h"

#include <stddef.h>

/* 当前F407未配置BMI088的SPI及片选引脚。 */
BSP_Status BSP_SPI_Select(BSP_SPI_Device device, bool selected)
{
    (void)selected;
    if ((device != BSP_SPI_IMU_ACCEL) && (device != BSP_SPI_IMU_GYRO))
    {
        return BSP_INVALID_ARGUMENT;
    }
    return BSP_UNSUPPORTED;
}

BSP_Status BSP_SPI_TransferByte(uint8_t transmit, uint8_t *receive, uint32_t timeout_ms)
{
    (void)transmit;
    (void)timeout_ms;
    if (receive == NULL)
    {
        return BSP_INVALID_ARGUMENT;
    }
    return BSP_UNSUPPORTED;
}
