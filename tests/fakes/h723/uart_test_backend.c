#include <assert.h>
#include "usart.h"
#include "uart_test_backend.h"

static DMA_HandleTypeDef dma;
UART_HandleTypeDef huart7 = { .hdmarx = &dma };
static UART_HandleTypeDef other_uart;
static uint8_t *dma_buffer;
static unsigned int starts;
static HAL_StatusTypeDef start_result = HAL_OK;

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length)
{
    assert(uart == &huart7 && length == 64U);
    starts++;
    dma_buffer = data;
    return start_result;
}

void TestUART_SetStartSuccess(bool success)
{
    start_result = success ? HAL_OK : HAL_ERROR;
}
unsigned int TestUART_GetStartCount(void)
{
    return starts;
}
bool TestUART_HalfTransferDisabled(void)
{
    return dma.disabled_interrupts == DMA_IT_HT;
}
uint8_t *TestUART_GetDmaBuffer(void)
{
    return dma_buffer;
}
void TestUART_ReceiveEvent(uint16_t position)
{
    HAL_UARTEx_RxEventCallback(&huart7, position);
}
void TestUART_OtherReceiveEvent(uint16_t position)
{
    HAL_UARTEx_RxEventCallback(&other_uart, position);
}
void TestUART_ReceiveError(void)
{
    HAL_UART_ErrorCallback(&huart7);
}
void TestUART_OtherReceiveError(void)
{
    HAL_UART_ErrorCallback(&other_uart);
}
