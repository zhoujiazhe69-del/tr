#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bsp_uart.h"
#include "board_config.h"
#include "uart_test_backend.h"

const Board_Config_t board_config = { .remote_uart_available = true };
static uint8_t received[128];
static unsigned int receive_count;
static unsigned int errors;
static void receiver(const uint8_t *data, uint16_t length)
{
    if (data == NULL)
    {
        assert(length == 0U);
        errors++;
        return;
    }
    assert(receive_count + length <= sizeof(received));
    memcpy(received + receive_count, data, length);
    receive_count += length;
}
static void other_receiver(const uint8_t *data, uint16_t length)
{
    (void)data;
    (void)length;
    assert(0);
}

int main(void)
{
    assert(BSP_UART_StartReceive(BSP_UART_REMOTE, NULL) == BSP_INVALID_ARGUMENT);
    assert(BSP_UART_StartReceive((BSP_UART_Id)-1, receiver) == BSP_INVALID_ARGUMENT);
    assert(BSP_UART_StartReceive(BSP_UART_IMU, receiver) == BSP_UNSUPPORTED);
    assert(TestUART_GetStartCount() == 0U);
    TestUART_SetStartSuccess(false);
    assert(BSP_UART_StartReceive(BSP_UART_REMOTE, receiver) == BSP_ERROR);
    TestUART_SetStartSuccess(true);
    assert(BSP_UART_StartReceive(BSP_UART_REMOTE, receiver) == BSP_OK);
    assert(TestUART_GetStartCount() == 2U && TestUART_HalfTransferDisabled());
    assert(BSP_UART_StartReceive(BSP_UART_REMOTE, receiver) == BSP_OK);
    assert(BSP_UART_StartReceive(BSP_UART_REMOTE, other_receiver) == BSP_BUSY);
    assert(TestUART_GetStartCount() == 2U);

    uint8_t *dma_buffer = TestUART_GetDmaBuffer();
    for (unsigned int i = 0; i < 64U; i++)
    {
        dma_buffer[i] = (uint8_t)i;
    }
    TestUART_OtherReceiveEvent(20U);
    assert(receive_count == 0U);
    TestUART_ReceiveEvent(60U);
    assert(receive_count == 60U);
    for (unsigned int i = 0; i < 4U; i++)
    {
        dma_buffer[i] = (uint8_t)(64U + i);
    }
    TestUART_ReceiveEvent(4U);
    assert(receive_count == 68U);
    for (unsigned int i = 0; i < 68U; i++)
    {
        assert(received[i] == i);
    }
    TestUART_ReceiveEvent(4U);
    assert(receive_count == 68U);

    TestUART_OtherReceiveError();
    assert(errors == 0U);
    TestUART_ReceiveError();
    assert(errors == 1U);
    assert(BSP_UART_StartReceive(BSP_UART_REMOTE, receiver) == BSP_OK);
    assert(TestUART_GetStartCount() == 3U);
    receive_count = 0U;
    memset(dma_buffer, 0xAB, 64U);
    TestUART_ReceiveEvent(64U);
    TestUART_ReceiveEvent(2U);
    assert(receive_count == 66U);
    for (unsigned int i = 0; i < receive_count; i++)
    {
        assert(received[i] == 0xAB);
    }
    puts("UART DMA reception, wraparound and restart checks passed");
}
