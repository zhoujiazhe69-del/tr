#ifndef BSP_TIME_H
#define BSP_TIME_H
#include <stdint.h>

void BSP_TimeInit(void);
void BSP_DelayUs(uint32_t delay_us);
void BSP_DelayMs(uint32_t delay_ms);
uint32_t BSP_GetCycleCount(void);
/* 板级 HAL 毫秒时基，不依赖 FreeRTOS 调度器；差值使用 uint32_t 处理回绕。 */
uint32_t BSP_GetTickMs(void);
uint32_t BSP_GetCpuFrequencyHz(void);
#endif
