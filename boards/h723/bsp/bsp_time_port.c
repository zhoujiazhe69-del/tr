#include "bsp_time.h"
#include "main.h"

/* Cortex-M DWT implementation; CMSIS comes from the selected board. */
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
    uint32_t cycles = (uint32_t)(((uint64_t)SystemCoreClock * delay_us) / 1000000ULL);
    uint32_t start  = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
    }
}
void BSP_DelayMs(uint32_t delay_ms)
{
    HAL_Delay(delay_ms);
}
uint32_t BSP_GetCycleCount(void)
{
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
