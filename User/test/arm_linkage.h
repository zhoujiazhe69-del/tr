#ifndef ARM_LINKAGE_H
#define ARM_LINKAGE_H

#include <stdbool.h>

typedef enum
{
    ARM_BOX_IDLE,
    ARM_BOX_CLOSING,
    ARM_BOX_LIFTING,
    ARM_BOX_LOWERING,
    ARM_BOX_OPEN_EMPTY,
    ARM_BOX_OPEN_PLACED,
    ARM_BOX_WAIT_LIFT
} Arm_Box_State_e;

/* 初始化或共用夹爪交接完成后，清除当前夹箱动作。 */
void arm_box_reset(void);

/* 同一阶段只触发一次，返回是否接收请求。 */
bool arm_box_pick_start(void);
bool arm_box_place_start(void);

/* 提交取箱或放箱请求后周期调用。 */
Arm_Box_State_e arm_box_run(void);

/* 周期调用。lift_ready 表示外部机构已到位，可以开始抬升。 */
Arm_Box_State_e arm_box_run_with_lift_ready(bool lift_ready);

/* 周期调用。suction_on 为吸盘开关，secured 表示本次已吸稳。 */
void arm_sky_suction_run(bool suction_on, bool secured);

#endif /* ARM_LINKAGE_H */
