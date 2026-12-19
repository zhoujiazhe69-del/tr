#ifndef GRIP_TEST_CONFIG_H
#define GRIP_TEST_CONFIG_H

#include "Arm_control.h"

/* 主机测试使用非零行程和夹取阈值。 */
#undef SKY_ID
#define SKY_ID                  1U
#undef GROUND_ZERO
#define GROUND_ZERO             -0.4f
#undef GROUND_MIN
#define GROUND_MIN              1.0f
#undef GROUND_MAX
#define GROUND_MAX              2.0f
#undef GROUND_A
#define GROUND_A                0.75f
#undef GROUND_B
#define GROUND_B                2.25f
#undef GROUND_TORQUE
#define GROUND_TORQUE           1.0f

#endif /* GRIP_TEST_CONFIG_H */
