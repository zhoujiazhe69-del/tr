#ifndef TEST_REMOTE_H
#define TEST_REMOTE_H

#include <stdint.h>

#include "Arm_control.h"
#include "motor_can.h"

#define REMOTE_CAN              MOTOR_DJI_CAN   // 四麦轮 M3508

/* 电调 ID 待定：1~8；0 表示跳过该轮，不发送指令。 */
#ifndef REMOTE_LF_ID
#define REMOTE_LF_ID            0U              // 左前
#endif
#ifndef REMOTE_RF_ID
#define REMOTE_RF_ID            0U              // 右前
#endif
#ifndef REMOTE_RB_ID
#define REMOTE_RB_ID            0U              // 右后
#endif
#ifndef REMOTE_LB_ID
#define REMOTE_LB_ID            0U              // 左后
#endif

/* 已去中值、加死区的通道值换算成轮速分量，单位 rpm/通道值。
 * 正负号可按遥控器方向调整。 */
#define REMOTE_FORWARD_SCALE      1.0f          // CH3 前后，优先使用
#define REMOTE_FORWARD_ONLY_SCALE 1.0f          // CH2 只前进，CH3 回中时使用
#define REMOTE_SIDE_SCALE         1.0f          // CH4 左右平移
#define REMOTE_GROUND_GRIP_SPEED  GROUND_MAX_SPEED // CH9 夹取靠近速度，输出轴 rad/s

typedef enum
{
    REMOTE_SKY_MODE = 0,
    REMOTE_GROUND_MODE,
    REMOTE_BALL_MODE,
    REMOTE_WAIT_MODE            // 尚无有效的 CH6 档位
} Remote_Mode_e;

typedef struct
{
    int16_t vx;                                // 左右轮速分量，rpm
    int16_t vy;                                // 前后轮速分量，rpm
    int16_t vw;                                // 自转轮速分量，rpm
    int16_t lf_speed;                          // 四轮转子目标转速，rpm
    int16_t rf_speed;
    int16_t rb_speed;
    int16_t lb_speed;
} Remote_Chassis_t;

extern Remote_Chassis_t remote_chassis;

/* 先注册 DJI、DM 反馈并启动对应 CAN，再调用 remote_init。 */
void remote_init(void);

/* 只测试上层机构，保留 CH6 三种模式，不初始化或控制底盘。 */
void remote_arm_init(void);

/* 只控制天空三台电机和吸盘。电机等开关动作，吸盘从首帧起跟随 CH7。 */
void remote_sky_only_init(void);

/* 每 1~5 ms 调用。CH9 切换当前夹爪的夹取和松开。
 * CH6 负档选大地，中档选球。CH7 控制一级抬升，夹爪未保持时低档给定 3.5 rad。
 * 大地和球模式都用 CH10 连续调节二级高度。切档后需重新拨 CH9 才控制共用夹爪。
 * 球模式 CH5 高档开吸盘，低档关吸盘。
 * CH6 正档选天空，CH5 切换水平和竖直，CH8 每按一次翻转 90°，CH7 正档开气泵。 */
void remote_run(void);

#endif /* TEST_REMOTE_H */
