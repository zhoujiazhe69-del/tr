#include "bsp_uart.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "board_config.h"
#include "usart.h"

#define BSP_UART_RX_BUF_SIZE 64U

static uint8_t rx_buff[BSP_UART_RX_BUF_SIZE];
static uint8_t rx_parse_buff[BSP_UART_RX_BUF_SIZE];
static uint16_t rx_dma_position;
static volatile uint8_t uart_rx_started;
static BSP_UART_RxCallback rx_callback;

#define DEBUG_RX_SIZE 128U

static DMA_HandleTypeDef debug_rx_dma;
static uint8_t debug_rx[DEBUG_RX_SIZE];
static uint16_t debug_rx_position;
static volatile bool debug_rx_started;
static BSP_UART_RxCallback debug_rx_callback;

static BSP_Status start_debug_receive(BSP_UART_RxCallback callback)
{
    if (debug_rx_started)
    {
        return (debug_rx_callback == callback) ? BSP_OK : BSP_BUSY;
    }
    if (huart3.Instance != USART3)
    {
        return BSP_ERROR;
    }
    if (huart3.hdmarx == NULL)
    {
        __HAL_RCC_DMA1_CLK_ENABLE();
        debug_rx_dma.Instance                 = DMA1_Stream1;
        debug_rx_dma.Init.Channel             = DMA_CHANNEL_4;
        debug_rx_dma.Init.Direction           = DMA_PERIPH_TO_MEMORY;
        debug_rx_dma.Init.PeriphInc           = DMA_PINC_DISABLE;
        debug_rx_dma.Init.MemInc              = DMA_MINC_ENABLE;
        debug_rx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
        debug_rx_dma.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
        debug_rx_dma.Init.Mode                = DMA_CIRCULAR;
        debug_rx_dma.Init.Priority            = DMA_PRIORITY_LOW;
        debug_rx_dma.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(&debug_rx_dma) != HAL_OK)
        {
            return BSP_ERROR;
        }
        __HAL_LINKDMA(&huart3, hdmarx, debug_rx_dma);
        HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5U, 0U);
        HAL_NVIC_ClearPendingIRQ(DMA1_Stream1_IRQn);
        HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    }

    debug_rx_callback = callback;
    debug_rx_position = 0U;
    debug_rx_started  = true;
    __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_DMA(&huart3, debug_rx, sizeof(debug_rx));
    if (result != HAL_OK)
    {
        debug_rx_started = false;
        return (result == HAL_BUSY) ? BSP_BUSY : BSP_ERROR;
    }
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    return BSP_OK;
}

void DMA1_Stream1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&debug_rx_dma);
}

/*---------------------------------------------------------------启动遥控接收---------------------------------------------------------------*/
BSP_Status BSP_UART_StartReceive(BSP_UART_Id id, BSP_UART_RxCallback callback)
{
    HAL_StatusTypeDef result;

    if (callback == NULL)
    {
        return BSP_INVALID_ARGUMENT;
    }
    if (id == BSP_UART_DEBUG)
    {
        return start_debug_receive(callback);
    }
    if (id != BSP_UART_REMOTE)
    {
        return (id == BSP_UART_IMU) ? BSP_UNSUPPORTED : BSP_INVALID_ARGUMENT;
    }
    if (!board_config.remote_uart_available)
    {
        return BSP_UNSUPPORTED;
    }
    if (uart_rx_started != 0U)
    {
        return (rx_callback == callback) ? BSP_OK : BSP_BUSY;
    }
    if ((huart2.hdmarx == NULL) || (huart2.hdmarx->Init.Mode != DMA_CIRCULAR))
    {
        return BSP_ERROR;
    }

    /* 启动 DMA 和开启 IDLE 中断必须成对完成，避免错误中断在中途终止接收。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    rx_callback     = callback;
    rx_dma_position = 0U;
    uart_rx_started = 1U;
    result          = HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_buff, sizeof(rx_buff));
    if (result == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    }
    else
    {
        uart_rx_started = 0U;
        /* F4 HAL 在 DMA 启动失败时也可能打开 IDLE 中断。 */
        if (result != HAL_BUSY)
        {
            __HAL_UART_DISABLE_IT(&huart2, UART_IT_IDLE);
        }
    }
    __set_PRIMASK(mask);

    if (result == HAL_OK)
    {
        return BSP_OK;
    }
    return (result == HAL_BUSY) ? BSP_BUSY : BSP_ERROR;
}

/*----------------------------------------------------------处理循环DMA新增的数据----------------------------------------------------------*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart3)
    {
        if (!debug_rx_started || (size == 0U) || (size > DEBUG_RX_SIZE))
        {
            return;
        }
        const uint16_t position = debug_rx_position;
        if ((size > position) || ((size == DEBUG_RX_SIZE) &&
                                  (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_TC)))
        {
            const uint16_t start = (position == DEBUG_RX_SIZE) ? 0U : position;
            debug_rx_callback(&debug_rx[start], size - start);
        }
        else if (size < position)
        {
            if (position < DEBUG_RX_SIZE)
            {
                debug_rx_callback(&debug_rx[position], DEBUG_RX_SIZE - position);
            }
            debug_rx_callback(debug_rx, size);
        }
        debug_rx_position = size;
        return;
    }
    uint16_t received = 0U;

    if ((huart != &huart2) || (uart_rx_started == 0U) || (rx_callback == NULL) ||
        (size == 0U) || (size > BSP_UART_RX_BUF_SIZE))
    {
        return;
    }

    if (size > rx_dma_position)
    {
        received = size - rx_dma_position;
        memcpy(rx_parse_buff, &rx_buff[rx_dma_position], received);
    }
    else if (size < rx_dma_position)
    {
        uint16_t tail_length = BSP_UART_RX_BUF_SIZE - rx_dma_position;

        memcpy(rx_parse_buff, &rx_buff[rx_dma_position], tail_length);
        memcpy(&rx_parse_buff[tail_length], rx_buff, size);
        received = tail_length + size;
    }
    else if ((size == BSP_UART_RX_BUF_SIZE) &&
             (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_TC))
    {
        /* 连续两次满缓冲区代表新一轮数据；同位置的IDLE通知不能重复交付。 */
        received = BSP_UART_RX_BUF_SIZE;
        memcpy(rx_parse_buff, rx_buff, received);
    }

    rx_dma_position = size;
    if (received > 0U)
    {
        rx_callback(rx_parse_buff, received);
    }
}

/* HAL完成DMA错误终止后通知上层，由下一次RC_Receive重新启动。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart == &huart3) && debug_rx_started)
    {
        debug_rx_started = false;
        debug_rx_callback(NULL, 0U);
        return;
    }
    if ((huart != &huart2) || (uart_rx_started == 0U))
    {
        return;
    }

    uart_rx_started = 0U;
    rx_dma_position = 0U;
    if (rx_callback != NULL)
    {
        rx_callback(NULL, 0U);
    }
}
