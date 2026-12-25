#ifndef TEST_MOTOR_CAN_H
#define TEST_MOTOR_CAN_H

#include "bsp_can.h"

/* 常规遥控、单模块测试和 HC04 调参共用同一接线。 */
#define MOTOR_DJI_CAN           BSP_CAN_BUS_1   // M2006、M3508
#define MOTOR_DM_CAN            BSP_CAN_BUS_2   // DM4310、DM4340P

#endif /* TEST_MOTOR_CAN_H */
