#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

void xPortSysTickHandler(void);
/* Preserve HAL ticks before and after the scheduler starts. */
void SysTick_Handler(void)
{
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        xPortSysTickHandler();
    }
}
