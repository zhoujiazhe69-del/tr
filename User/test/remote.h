#ifndef TEST_REMOTE_H
#define TEST_REMOTE_H

#include <stdint.h>

#include "bsp_can.h"

/* 四麦轮暂按 M3508 接入；CAN 分配待定，接线确定后修改。 */
#ifndef REMOTE_CAN
#define REMOTE_CAN              BSP_CAN_BUS_1    // 暂用 CAN1
#endif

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
#define REMOTE_GROUND_GRIP_SPEED  0.3f          // CH8 夹取靠近速度，输出轴 rad/s

typedef enum
{
    REMOTE_SKY_MODE = 0,
    REMOTE_GROUND_MODE,
    REMOTE_BALL_MODE
} Remote_Mode_e;

#ifndef REMOTE_MODE
#define REMOTE_MODE             REMOTE_SKY_MODE
#endif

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

/* 先注册 DJI、DM 反馈并启动对应 CAN，再调用 remote_init。
 * remote_run 每 1~5 ms 调用，处理底盘和当前模式。 */
void remote_init(void);
/* 只控制天空的三台电机，等遥控开关动作后才给运动目标。 */
void remote_sky_only_init(void);
void remote_run(void);

#endif /* TEST_REMOTE_H */
