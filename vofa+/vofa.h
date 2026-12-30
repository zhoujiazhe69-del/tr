#ifndef VOFA_H
#define VOFA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

// VOFA+ 数据协议：JustFloat 为二进制帧，FireWater 为逗号分隔文本
typedef enum
{
    VOFA_MODE_JUSTFLOAT = 0,
    VOFA_MODE_FIREWATER
} Vofa_Mode_e;

// 数据出口：USB CDC 有线，或 USART1 接无线串口
typedef enum
{
    VOFA_TRANSPORT_USB = 0,
    VOFA_TRANSPORT_UART1
} Vofa_Transport_e;

// 选择协议，默认 JustFloat；重新初始化会清掉模式
void Vofa_Init(Vofa_Mode_e mode);

// 选择数据出口，默认 USB；无线调参时切到 UART1
void Vofa_SetTransport(Vofa_Transport_e transport);

// 发送一组通道，count 最大 8；每帧发完立即推一次
void Vofa_Send(const float *channels, uint8_t count);

// 调参最常用的三通道：目标、实际、电流
void Vofa_Send3(float ch0, float ch1, float ch2);

#ifdef __cplusplus
}
#endif

#endif
