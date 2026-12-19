#ifndef LIFT_H
#define LIFT_H

#include "Arm_control.h"

#define LIFT_CAN                SKY_CAN         // CAN 分配待定，暂沿用 SKY_CAN

/* 一级：DM4340。ID 待定，0 表示跳过该电机。 */
#ifndef LIFT1_ID
#define LIFT1_ID                0U
#endif
#define LIFT1_DIR               1               // 上升方向，1 或 -1
#define LIFT1_ZERO              0.0f            // 收回零位对应的 DM 反馈位置，rad
#define LIFT1_KP                1.0f            // MIT 位置刚度
#define LIFT1_KD                0.5f            // MIT 速度阻尼

/* 二级：M3508，电调 ID 为 1~8，与同路 M2006 使用不同 ID。 */
#ifndef LIFT2_ID
#define LIFT2_ID                0U
#endif
#define LIFT2_DIR               1               // 上升方向，1 或 -1
#define LIFT2_ZERO              0               // 收回零位对应的转子累计编码值
#define LIFT2_RATIO             (3591.0f / 187.0f)   // M3508 P19 减速比

/* 先注册电机回调并启动 CAN，再调用一次 lift_init，返回 BSP_CAN_OK 后开始控制。
 * 初始化含 15 ms 的配置等待，放在循环外；PID 参数沿用现有 M3508 起始值。
 * 两个控制函数每 1~5 ms 调用，angle 为输出轴目标角度，单位 rad，按机构行程传入。
 * 目标相对各自机构零位，增大为上升，0 为回零位；M3508 累计角度从首次反馈处计数。
 * 两级 ID 默认 0，对应电机不发送指令。 */
BSP_CAN_Status_e lift_init(void);
void first_lift(float angle);
void second_lift(float angle);

#endif /* LIFT_H */
