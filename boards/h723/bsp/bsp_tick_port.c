#include "FreeRTOS.h"
#include "task.h"

void xPortSysTickHandler(void);

/* TIM6 负责递增 HAL tick，SysTick 只供 FreeRTOS 使用。 */
void SysTick_Handler(void)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        xPortSysTickHandler();
    }
}
