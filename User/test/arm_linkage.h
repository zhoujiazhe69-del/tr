#ifndef ARM_LINKAGE_H
#define ARM_LINKAGE_H

#include <stdbool.h>
#include <stdint.h>

/* ---------------- 大地夹箱与放箱 ---------------- */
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
/* 指定放箱高度，单位 rad。下降到位前保持夹紧。 */
bool arm_box_place_start_at(float angle_rad);

/* 提交取箱或放箱请求后周期调用。 */
Arm_Box_State_e arm_box_run(void);

/* 周期调用。lift_ready 表示外部机构已到位，可以开始抬升。 */
Arm_Box_State_e arm_box_run_with_lift_ready(bool lift_ready);
/* 指定夹住后的一级抬升目标，单位 rad。 */
Arm_Box_State_e arm_box_run_with_lift_target(bool lift_ready, float lift_rad);

/* ---------------- 天空方块夹取联动 ---------------- */
typedef enum
{
    ARM_SKY_IDLE,
    ARM_SKY_GRIPPING,
    ARM_SKY_LOWERING,
    ARM_SKY_OPENING,
    ARM_SKY_WAITING,
    ARM_SKY_RAISING,
    ARM_SKY_READY  // DM 已抬升到位，可执行翻转
} Arm_Sky_State_e;

/* 注册反馈并启动 CAN 后调用，初始化天空执行机构和联动状态。 */
void arm_sky_pick_init(void);
/* 请求夹取。空闲或上一次抬升完成时接收。 */
bool arm_sky_pick_start(void);
/* 每 1~5 ms 调用，执行联动并返回当前阶段。 */
Arm_Sky_State_e arm_sky_pick_run(void);
/* 累计有符号翻转步数，每步 90°。抬升到位后执行，溢出时返回 false。 */
bool arm_sky_flip_add(int32_t steps);
/* 设置吸盘状态，从下一个周期生效。联动开始下放时自动开泵一次。 */
void arm_sky_suction_set(bool on);

/* ---------------- 天空吸盘独立回位 ---------------- */
/* 由独立入口周期调用。suction_on 为吸盘开关，secured 表示本次已吸稳。 */
void arm_sky_suction_run(bool suction_on, bool secured);

#endif /* ARM_LINKAGE_H */
