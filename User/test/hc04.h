#ifndef HC04_H
#define HC04_H

#include "bsp_can.h"
#include "bsp_types.h"

/* F407 调参入口。CAN 和 USART3 硬件初始化后调用，周期为 2 ms。 */
BSP_Status hc04_init(void);
void hc04_run(void);

/* hc04_init 前可改电机 ID，0 跳过。大地 DM 限 CAN2，抬升 M3508 限 CAN1。 */
BSP_Status hc04_set_dm(BSP_CAN_Bus_e bus, uint32_t id);
BSP_Status hc04_set_m3508(BSP_CAN_Bus_e bus, uint8_t id);

#endif /* HC04_H */
