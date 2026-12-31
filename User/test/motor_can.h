#ifndef TEST_MOTOR_CAN_H
#define TEST_MOTOR_CAN_H

#include "bsp_can.h"

/* 编译选项统一选择达妙与 DJI 的接线。 */
#if defined(ARM_DM_ON_CAN1)
#define MOTOR_DJI_CAN BSP_CAN_BUS_2  // M2006、M3508
#define MOTOR_DM_CAN  BSP_CAN_BUS_1  // DM4310、DM4340P
#else
#define MOTOR_DJI_CAN BSP_CAN_BUS_1  // M2006、M3508
#define MOTOR_DM_CAN  BSP_CAN_BUS_2  // DM4310、DM4340P
#endif

#endif /* TEST_MOTOR_CAN_H */
