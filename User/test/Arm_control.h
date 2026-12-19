#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_can.h"

/* ---------------- 天空机械臂总入口 ---------------- */
#define SKY_CAN                 BSP_CAN_BUS_2   // 天空方块三台电机共用 CAN2

/* 注册反馈回调并启动 CAN 后调用。动作函数按 1~5 ms 周期调用。 */
void sky_init(void);

/* ---------------- 天空 M2006 夹爪 ---------------- */
#define SKY_ID                  2U              // M2006 夹爪的 C610 电调 ID
#define SKY_RATIO               36.0f           // M2006 P36 减速比
#define SKY_MAX_RPM             35.0f           // 夹取时的输出轴速度上限，rpm
#define SKY_HOME_RPM            (-35.0f)        // 夹取的输出轴速度，rpm
#define SKY_ZERO_RPM            35.0f           // 张开确认零点的输出轴速度，rpm
#define SKY_ZERO_CURRENT_MA     3500            // 张开方向的转矩电流阈值，mA
#define SKY_ZERO_CONFIRM_MS     100U            // 张开零点所需的连续过流时间，ms
#define SKY_HOME_CURRENT_MA     3500            // C610 反馈转矩电流绝对值阈值，mA
#define SKY_HOME_CONFIRM_MS     300U            // 夹取成功所需的连续过流时间，ms
#define SKY_HOME_LIMIT_MA       4000.0f         // 张开确认和夹取的电流指令限幅，mA
#define SKY_HOLD_LIMIT_MA       2500.0f         // 确认夹取后持续夹紧的电流指令限幅，mA
#define SKY_HOME_MAX_TRAVEL_ECD 1862744         // 相对机械零点允许减少的累计编码计数

typedef enum
{
    SKY_GRIP_IDLE = 0,
    SKY_GRIP_WAITING_FEEDBACK,              // 保留枚举值，兼容已有调用方
    SKY_GRIP_APPROACH,                      // 保留枚举值，兼容已有调用方
    SKY_GRIP_POSITION_B,                    // 保留枚举值，兼容已有调用方
    SKY_GRIP_HOLDING,                       // 已确认夹取，速度环继续夹紧
    SKY_GRIP_OPENING,
    SKY_GRIP_HOMING,
    SKY_GRIP_HOME_HOLD,                     // 已确认张开零点，零电流输出
    SKY_GRIP_HOME_FAULT                    // 夹取达到行程上限，锁定零输出
} Sky_Grip_State_e;

extern Sky_Grip_State_e sky_grip_state;

/* 输出零电流并准备开始一次新的零点确认。 */
void sky_grip_init(void);
/* 周期张开寻零，电流连续达阈值后记录机械零点并返回 true。 */
bool sky_grip_confirm_zero(void);
/* 按默认速度夹取，确认夹住后返回 true。 */
bool sky_home(void);
/* 正数为夹取速度幅值，单位为输出轴 rad/s；负数松开，0 停止。 */
void sky_grip(float speed);
/* 周期张开至挡块并确认零点，行程故障由 sky_grip_init 清除。 */
void sky_release(void);

/* ---------------- 天空达妙旋转 ---------------- */
#define SKY_ARM_DM_CAN          SKY_CAN
#define SKY_ARM_DM_MAX_RAD_S    0.20f           // 位置速度模式的默认输出轴限速
#define SKY_ARM_DM_DEADBAND_RAD (3.0f * 0.01745329252f) // 目标两侧各 3°
#define SKY_ARM_DM_4310_OC_A    5.25f           // DM-J4310-2EC V1.1 过流保护阈值，A
#define SKY_ARM_DM_4340P_OC_A   4.0f            // DM-J4340P-2EC 过流保护阈值，A
#define SKY_ARM_DM_CURRENT_FS_A 10.26f          // 上述 DM43 驱动的相电流基准，A

#ifndef SKY_ARM_DM_OC_A
#define SKY_ARM_DM_OC_A         SKY_ARM_DM_4310_OC_A
#endif
#define SKY_ARM_DM_OC_RATIO     (SKY_ARM_DM_OC_A / SKY_ARM_DM_CURRENT_FS_A)

#ifndef SKY_ARM_DM_ID
#define SKY_ARM_DM_ID           0U              // 达妙电机 ID，0 跳过
#endif
#ifndef SKY_ARM_DM_DIR
#define SKY_ARM_DM_DIR
#endif

/* 绑定已按位置速度模式使能的达妙，ID 为 0 时清除绑定。 */
void sky_dm_bind_enabled(BSP_CAN_Bus_e bus, uint32_t id);

/* 提供下一次达妙动作使用的位置反馈，单位 rad。 */
void sky_dm_update_position(float position_rad);

/* 写入天空达妙的过流保护寄存器，设置保存在驱动器 RAM。 */
BSP_CAN_Status_e sky_dm_write_overcurrent(BSP_CAN_Bus_e bus, uint32_t id);

/* 读取或修改位置速度模式的输出轴限速，单位 rad/s。 */
float sky_dm_get_speed_limit(void);
void sky_dm_set_speed_limit(float speed_rad_s);

/* 返回转出或返回的绝对目标，单位 rad。 */
float sky_dm_target_rad(bool forward);

/* 确认达妙已有有效位置反馈，供转出前检查。 */
bool dm_init_angle(void);

/* 周期调用，转到并保持达妙输出轴位置 1.618 rad。 */
void dm_trun(void);

/* 返回并保持达妙输出轴初始角度。 */
void dm_turnback(void);

/* ---------------- 天空 M3508 翻转 ---------------- */
#define SKY_ARM_M3508_CAN       SKY_CAN
#ifndef SKY_ARM_M3508_ID
#define SKY_ARM_M3508_ID        0U              // C620 电调 ID，填 1～8，避开 SKY_ID，0 跳过
#endif
#ifndef SKY_ARM_M3508_DIR
#define SKY_ARM_M3508_DIR
#endif
#define SKY_ARM_M3508_RATIO     (3591.0f / 187.0f) // M3508 P19 减速比
#define SKY_ARM_M3508_LIMIT_RAW 12288.0f           // C620 电流指令幅值，对应 15 A

/* 初始化翻转电机，方向为 1 或 -1。 */
bool sky_flip_init(uint32_t id, int direction);

/* 周期调用，以首次取得的位置为起点翻转 90°。 */
void m3508_turn(void);

/* ---------------- 大地 DM4340 夹爪 ---------------- */
#define GROUND_CAN              BSP_CAN_BUS_1   // 暂用 CAN1
#define GROUND_ID               0x03U           // DM4340，MIT 模式
#define GROUND_DIR              1               // 夹取方向，1 或 -1
#define GROUND_MAX_RPM          45.0f           // 输出轴速度上限，rpm
#define GROUND_MAX_SPEED        (GROUND_MAX_RPM * 6.28318530718f / 60.0f)

/* 位置使用 DM 反馈的输出轴 rad，直接按设置执行，0 也是实际位置值。 */
#define GROUND_ZERO             0.0f            // 松开目标
#define GROUND_MIN              0.0f            // 扭矩检测区间下界
#define GROUND_MAX              0.0f            // 扭矩检测区间上界
#define GROUND_A                0.0f            // 扭矩超过阈值后的目标
#define GROUND_B                0.0f            // 进入区间后的默认目标
#define GROUND_KP               1.0f            // MIT 位置刚度
#define GROUND_KD               0.5f            // MIT 速度阻尼
#define GROUND_TORQUE           0.0f            // 扭矩阈值，N·m；0 关闭判断

typedef enum
{
    GROUND_GRIP_IDLE = 0,
    GROUND_GRIP_STARTING,
    GROUND_GRIP_APPROACH,
    GROUND_GRIP_POSITION_B,
    GROUND_GRIP_HOLDING,                    // 已锁定 A 目标
    GROUND_GRIP_OPENING
} Ground_Grip_State_e;

extern Ground_Grip_State_e ground_grip_state;
extern BSP_CAN_Status_e ground_grip_can_status;

BSP_CAN_Status_e ground_init(void);
void ground_grip(float speed);
/* 沿用夹取流程，angle_rad 指定 B 目标，单位为 DM 反馈的输出轴 rad。 */
void ground_grip_to(float speed, float angle_rad);
/* 松开并清除 A 目标锁定，周期发送机械零点的位置目标。 */
void ground_release(void);

/* torque、limit：N·m；比较扭矩绝对值，limit 为 0 时不触发。 */
bool grip_torque_check(float torque, float limit);

#endif /* ARM_CONTROL_H */
