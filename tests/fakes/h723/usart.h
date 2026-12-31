#ifndef TEST_USART_H
#define TEST_USART_H
#include <stdint.h>

typedef struct
{
    uint32_t disabled_interrupts;
} DMA_HandleTypeDef;
typedef struct
{
    DMA_HandleTypeDef *hdmarx;
} UART_HandleTypeDef;
typedef enum
{
    HAL_OK = 0,
    HAL_ERROR
} HAL_StatusTypeDef;
extern UART_HandleTypeDef huart7;
#define DMA_IT_HT                     1U
#define __HAL_UART_CLEAR_PEFLAG(h)    ((void)(h))
#define __HAL_UART_CLEAR_FEFLAG(h)    ((void)(h))
#define __HAL_UART_CLEAR_NEFLAG(h)    ((void)(h))
#define __HAL_UART_CLEAR_OREFLAG(h)   ((void)(h))
#define __HAL_UART_CLEAR_IDLEFLAG(h)  ((void)(h))
#define __HAL_DMA_DISABLE_IT(h, mask) ((h)->disabled_interrupts |= (mask))
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);
#endif
