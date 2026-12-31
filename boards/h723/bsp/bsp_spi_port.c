#include "bsp_spi.h"
#include "board_config.h"
#include "spi.h"
#include "main.h"

BSP_Status BSP_SPI_Select(BSP_SPI_Device device, bool selected)
{
    if (!board_config.imu_available)
    {
        return BSP_UNSUPPORTED;
    }
    GPIO_PinState state = selected ? GPIO_PIN_RESET : GPIO_PIN_SET;
    if (device == BSP_SPI_IMU_ACCEL)
    {
        HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, state);
    }
    else if (device == BSP_SPI_IMU_GYRO)
    {
        HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, state);
    }
    else
    {
        return BSP_INVALID_ARGUMENT;
    }
    return BSP_OK;
}
BSP_Status BSP_SPI_TransferByte(uint8_t transmit, uint8_t *receive, uint32_t timeout_ms)
{
    if (receive == NULL)
    {
        return BSP_INVALID_ARGUMENT;
    }
    if (!board_config.imu_available)
    {
        return BSP_UNSUPPORTED;
    }
    return HAL_SPI_TransmitReceive(&hspi2, &transmit, receive, 1U, timeout_ms) == HAL_OK
               ? BSP_OK
               : BSP_ERROR;
}
