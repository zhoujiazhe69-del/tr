#include "bsp_uart.h"
#include "board_config.h"
#include "usart.h"
#include <stddef.h>
#include <string.h>

#define BSP_UART_RX_BUF_SIZE 64U
static uint8_t rx_buff[BSP_UART_RX_BUF_SIZE] __attribute__((section(".uart7_rx"), aligned(32)));
static uint8_t rx_parse_buff[BSP_UART_RX_BUF_SIZE];
static uint16_t rx_dma_position;
static uint8_t uart_rx_started;
static BSP_UART_RxCallback rx_callback;

/* The existing board uses UART7 for the remote. Other roles are unconfigured. */
BSP_Status BSP_UART_StartReceive(BSP_UART_Id id, BSP_UART_RxCallback callback)
{
    if (callback == NULL)
    {
        return BSP_INVALID_ARGUMENT;
    }
    if (id != BSP_UART_REMOTE)
    {
        return (id == BSP_UART_DEBUG || id == BSP_UART_IMU) ? BSP_UNSUPPORTED : BSP_INVALID_ARGUMENT;
    }
    if (!board_config.remote_uart_available)
    {
        return BSP_UNSUPPORTED;
    }
    if (uart_rx_started != 0U)
    {
        return rx_callback == callback ? BSP_OK : BSP_BUSY;
    }

    rx_callback = callback;
    __HAL_UART_CLEAR_PEFLAG(&huart7);
    __HAL_UART_CLEAR_FEFLAG(&huart7);
    __HAL_UART_CLEAR_NEFLAG(&huart7);
    __HAL_UART_CLEAR_OREFLAG(&huart7);
    __HAL_UART_CLEAR_IDLEFLAG(&huart7);
    rx_dma_position = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, rx_buff, sizeof(rx_buff)) != HAL_OK)
    {
        return BSP_ERROR;
    }
    if (huart7.hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(huart7.hdmarx, DMA_IT_HT);
    }
    uart_rx_started = 1U;
    return BSP_OK;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    uint16_t received = 0U;
    if (huart != &huart7 || rx_callback == NULL)
    {
        return;
    }
    if (size > BSP_UART_RX_BUF_SIZE)
    {
        size = BSP_UART_RX_BUF_SIZE;
    }
    if (size > rx_dma_position)  // 没回绕
    {
        received = size - rx_dma_position;
        memcpy(rx_parse_buff, &rx_buff[rx_dma_position], received);
    }
    else if (size < rx_dma_position)  // 回绕
    {
        uint16_t tail_length = BSP_UART_RX_BUF_SIZE - rx_dma_position;
        memcpy(rx_parse_buff, &rx_buff[rx_dma_position], tail_length);
        memcpy(&rx_parse_buff[tail_length], rx_buff, size);
        received = tail_length + size;
    }
    rx_dma_position = (size == BSP_UART_RX_BUF_SIZE) ? 0U : size;

    if (received > 0U)
    {
        rx_callback(rx_parse_buff, received);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart7)
    {
        uart_rx_started = 0U;
        if (rx_callback != NULL)
        {
            rx_callback(NULL, 0U);
        }
    }
}
