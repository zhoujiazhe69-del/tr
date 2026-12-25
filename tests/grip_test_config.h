#ifndef GRIP_TEST_CONFIG_H
#define GRIP_TEST_CONFIG_H

#include "Arm_control.h"

/* 主机测试使用备用电机 ID 和夹取行程。 */
#undef SKY_ID
#define SKY_ID                  1U
#undef GROUND_DIR
#define GROUND_DIR              1
#undef GROUND_ZERO
#define GROUND_ZERO             -0.4f
#undef GROUND_MIN
#define GROUND_MIN              1.0f
#undef GROUND_MAX
#define GROUND_MAX              2.0f

#endif /* GRIP_TEST_CONFIG_H */
