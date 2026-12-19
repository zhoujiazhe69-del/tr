#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

void xPortSysTickHandler(void);

/* HAL与FreeRTOS共用1ms的SysTick，HAL只在此处递增一次。 */
_Static_assert(configTICK_RATE_HZ == 1000U, "Shared HAL SysTick requires a 1 kHz RTOS tick");

void SysTick_Handler(void)
{
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        xPortSysTickHandler();
    }
}
