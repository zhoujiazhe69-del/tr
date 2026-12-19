#include "bsp_time.h"
#include "main.h"

#define BSP_TIME_DELAY_CHUNK_US         1000U                   //分段计算，避免长延时的周期数溢出

/*---------------------------------------------------------------初始化周期计数---------------------------------------------------------------*/
void BSP_TimeInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void BSP_DelayUs(uint32_t delay_us)
{
    if (delay_us == 0U)
    {
        return;
    }
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        BSP_TimeInit();
    }

    while (delay_us > 0U)
    {
        uint32_t chunk_us = (delay_us > BSP_TIME_DELAY_CHUNK_US) ? BSP_TIME_DELAY_CHUNK_US : delay_us;
        uint32_t cycles = (uint32_t)(((uint64_t)SystemCoreClock * chunk_us) / 1000000ULL);
        uint32_t start = DWT->CYCCNT;

        while ((uint32_t)(DWT->CYCCNT - start) < cycles)
        {
        }
        delay_us -= chunk_us;
    }
}

void BSP_DelayMs(uint32_t delay_ms)
{
    HAL_Delay(delay_ms);
}

uint32_t BSP_GetCycleCount(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        BSP_TimeInit();
    }
    return DWT->CYCCNT;
}

uint32_t BSP_GetCpuFrequencyHz(void)
{
    return SystemCoreClock;
}

uint32_t BSP_GetTickMs(void)
{
    return HAL_GetTick();
}
