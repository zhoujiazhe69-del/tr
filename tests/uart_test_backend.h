#ifndef UART_TEST_BACKEND_H
#define UART_TEST_BACKEND_H
#include <stdbool.h>
#include <stdint.h>

/* Test-only hooks. Each board simulates its own HAL behind these helpers. */
void TestUART_SetStartSuccess(bool success);
unsigned int TestUART_GetStartCount(void);
bool TestUART_HalfTransferDisabled(void);
uint8_t *TestUART_GetDmaBuffer(void);
void TestUART_ReceiveEvent(uint16_t position);
void TestUART_OtherReceiveEvent(uint16_t position);
void TestUART_ReceiveError(void);
void TestUART_OtherReceiveError(void);
#endif
