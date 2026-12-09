#ifndef _FREERTOS_START_H_
#define _FREERTOS_START_H_

#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal.h"

void freertos_start(void);

extern TaskHandle_t remote_task_handle;
extern TaskHandle_t imu_task_handle;
extern TaskHandle_t chassis_task_handle;
extern TaskHandle_t arm_task_handle;
extern TaskHandle_t motor_tx_task_handle;
extern TaskHandle_t debug_task_handle;


#endif
