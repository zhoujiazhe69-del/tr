#ifndef GROUND_PICKUP_H
#define GROUND_PICKUP_H

#include <stdbool.h>

#include "bsp_can.h"

#define GROUND_PICKUP_PERIOD_MS 2U

/* 板级外设初始化完成后调用。 */
BSP_CAN_Status_e ground_pickup_init(void);

/* 周期执行夹取、抬升、搬下和松爪，松爪到位后开始下一轮。 */
void ground_pickup_run(void);

/* 发起搬下，返回是否接收请求。一级回到 2.4 rad 后松爪。 */
bool ground_putdown_start(void);

#endif /* GROUND_PICKUP_H */
