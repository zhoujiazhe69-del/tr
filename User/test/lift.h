#ifndef LIFT_H
#define LIFT_H

#include <stdbool.h>
#include <stdint.h>

#include "dji_motor.h"
#include "motor_can.h"

#define LIFT_CAN MOTOR_DJI_CAN  // 二级 M3508

/* ---------------- 一级抬升：DM4340P MIT ---------------- */
#define LIFT1_CAN MOTOR_DM_CAN  // 一级 DM4340P
#ifndef LIFT1_ID
#define LIFT1_ID 3U  // 一级 DM4340P，0 跳过
#endif
#define LIFT1_DIR          1      // 上升方向，1 或 -1
#define LIFT1_ZERO         0.0f   // 收回零位对应的 DM 反馈位置，rad
#define LIFT1_LOW_RAD      0.0f   // CH7 负档，相对收回零位
#define LIFT1_MID_RAD      3.5f   // CH7 中档
#define LIFT1_HIGH_RAD     8.0f   // CH7 正档
#define LIFT1_SPEED_RAD_S  6.0f   // MIT 速度给定幅值上限，输出轴 rad/s
#define LIFT1_KP           50.0f  // MIT 位置误差增益
#define LIFT1_KD           2.0f   // MIT 速度误差增益
#define LIFT1_TORQUE_FF_NM 2.0f   // MIT 前馈扭矩 t_ff，N·m

/* 将相对机构零位的目标角度换算为电机反馈坐标，单位 rad。 */
static inline float first_lift_target_rad(float angle_rad)
{
    return LIFT1_ZERO + angle_rad * LIFT1_DIR;
}

/* 周期发送相对收回零位的输出轴目标角度，单位 rad，正数上升。 */
void first_lift(float angle);
/* 锁存当前位置，周期维持位置闭环与前馈。 */
void first_lift_hold(void);
/* 遥控待机时维持一级达妙使能，输出零增益帧。 */
void first_lift_standby(void);
/* 一级抬升最近的初始化或控制发送结果。 */
extern volatile BSP_CAN_Status_e lift1_can_status;
/* 退出一级抬升控制时清除 MIT 速度、增益和前馈。 */
BSP_CAN_Status_e first_lift_stop(void);

/* ---------------- 二级抬升：M3508 ---------------- */
#ifndef LIFT2_ID
#define LIFT2_ID 7U  // 二级 M3508，0 跳过
#endif
#define LIFT2_DIR              1                   // 上升方向，1 或 -1
#define LIFT2_ZERO             0                   // 原角度接口使用的配置零位
#define LIFT2_RATIO            (3591.0f / 187.0f)  // M3508 P19 减速比
#define LIFT2_ZERO_RPM         (-10.0f)            // 向编码值减小的最高位寻零的输出轴转速，rpm
#define LIFT2_ZERO_CURRENT_RAW 3500                // 寻零电流阈值，C620 反馈原始值，待上板整定
#define LIFT2_ZERO_LIMIT_RAW   4915.0f             // 寻零时的电流指令限幅，C620 原始值
#define LIFT2_ZERO_CONFIRM_MS  100U                // 连续超过阈值的确认时间，ms
#ifndef LIFT2_LEVEL_2_ECD
#define LIFT2_LEVEL_2_ECD 149626  // 中档相对最高档零点的转子编码计数
#endif
#ifndef LIFT2_LEVEL_3_ECD
#define LIFT2_LEVEL_3_ECD 316467  // 最低档相对最高档零点的转子编码计数
#endif

typedef enum
{
    LIFT2_LEVEL_1 = 1,
    LIFT2_LEVEL_2,
    LIFT2_LEVEL_3
} Lift2_Level_e;

/* 单独初始化二级 M3508，启动 CAN 后、进入控制循环前调用。 */
void second_lift_init(void);
/* 调参时可指定电调 ID，0 跳过。返回实际使用的电机对象。 */
DJI_Motor_t *second_lift_init_motor(uint8_t id);
/* 更新寻零和定位共用的速度环增益，仍使用对应阶段的电流限幅。 */
void second_lift_set_speed_pid(float kp, float ki, float kd);
/* 停止输出。如果正在寻零，下次运行重新确认零点。 */
void second_lift_stop(void);
/* 已寻零时锁存并保持当前位置，未完成的寻零暂停。 */
void second_lift_hold(void);
/* 角度以配置零位为基准，单位 rad，正数上升。累计编码从首次反馈处计数。 */
void second_lift(float angle);

/* 周期调用。目标和容差均为转子计数，零点为首次反馈位置。到位时返回 true。 */
bool second_lift_position_ecd(int32_t target_ecd, uint32_t tolerance_ecd);

/* 按输出轴速度 home_rpm 寻零，再按相对零点的有符号转子计数定位。 */
bool second_lift_home_position_ecd(float home_rpm, int32_t offset_ecd, uint32_t tolerance_ecd);

/* 周期调用。初始化后先向最高位寻零，零点为最高档 1 级，此档忽略 target_ecd。
 * 2、3 级的 target_ecd 是相对零点的非负转子编码计数，一圈为 8192 计数。
 * 1 级在确认零点或提交位置目标时返回 true，其他档位在提交位置目标后返回 true。 */
bool second_lift_run(Lift2_Level_e level, int32_t target_ecd);

/* 兼容原来的分档调用，统一转给 second_lift_run。 */
bool second_lift_1(void);
bool second_lift_2(int32_t target_ecd);
bool second_lift_3(int32_t target_ecd);

/* ---------------- 抬升总初始化 ---------------- */
/* 注册反馈并启动 CAN 后调用。一级使能含 15 ms 配置等待。
 * 每 1~5 ms 调用一级待机或控制函数，续发尚未完成的配置。 */
BSP_CAN_Status_e lift_init(void);

#endif /* LIFT_H */
