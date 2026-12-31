#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "motor_can.h"
#include "dm_motor.h"

#define SKY_CAN MOTOR_DJI_CAN  // 天空 M2006 夹爪

/* ---------------- 天空 M2006 夹爪 ---------------- */
#define SKY_ID                  6U        // M2006 夹爪的 C610 电调 ID
#define SKY_RATIO               36.0f     // M2006 P36 减速比
#define SKY_MAX_RPM             35.0f     // 夹取时的输出轴速度上限，rpm
#define SKY_HOME_RPM            (-35.0f)  // 夹取的输出轴速度，rpm
#define SKY_ZERO_RPM            35.0f     // 张开确认零点的输出轴速度，rpm
#define SKY_ZERO_CURRENT_MA     3500      // 张开方向的转矩电流阈值，mA
#define SKY_ZERO_CONFIRM_MS     100U      // 张开零点所需的连续过流时间，ms
#define SKY_HOME_CURRENT_MA     3500      // C610 反馈转矩电流绝对值阈值，mA
#define SKY_HOME_CONFIRM_MS     300U      // 夹取成功所需的连续过流时间，ms
#define SKY_HOME_LIMIT_MA       4000.0f   // 张开确认和夹取的电流指令限幅，mA
#define SKY_HOLD_LIMIT_MA       2500.0f   // 确认夹取后持续夹紧的电流指令限幅，mA
#define SKY_HOME_MAX_TRAVEL_ECD 1862744   // 相对机械零点允许减少的累计编码计数

typedef enum
{
    SKY_GRIP_IDLE = 0,
    SKY_GRIP_WAITING_FEEDBACK,  // 保留枚举值，兼容已有调用方
    SKY_GRIP_APPROACH,          // 保留枚举值，兼容已有调用方
    SKY_GRIP_POSITION_B,        // 保留枚举值，兼容已有调用方
    SKY_GRIP_HOLDING,           // 已确认夹取，速度环继续夹紧
    SKY_GRIP_OPENING,
    SKY_GRIP_HOMING,
    SKY_GRIP_HOME_HOLD,  // 已确认张开零点，零电流输出
    SKY_GRIP_HOME_FAULT  // 夹取达到行程上限，锁定零输出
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
#define SKY_ARM_DM_CAN                  MOTOR_DM_CAN
#define SKY_ARM_DM_MAX_RAD_S            3.0f                     // MIT 输出轴位置给定推进速度，rad/s
#define SKY_ARM_DM_MAX_ERROR_RAD        (3.0f * 0.01745329252f)  // 轨迹给定与反馈的最大偏差
#define SKY_ARM_DM_MIT_KP               14.2f                    // MIT 位置误差增益
#define SKY_ARM_DM_MIT_KD               0.5f                     // MIT 速度误差增益
#define SKY_ARM_DM_HORIZONTAL_RAD       0.0f                     // 水平回位对应的电机反馈角度，rad
#define SKY_ARM_DM_UPRIGHT_RAD          1.5707963f               // 直立转出对应的电机反馈角度，rad
#define SKY_ARM_DM_GRAVITY_OFFSET_NM    0.26f                    // 空载重力前馈常量项，N·m
#define SKY_ARM_DM_GRAVITY_AMPLITUDE_NM 1.23f                    // 空载重力前馈余弦项幅值，N·m
#define SKY_ARM_DM_4310_OC_A            5.25f                    // DM-J4310-2EC V1.1 过流保护阈值，A
#define SKY_ARM_DM_4340P_OC_A           4.0f                     // DM-J4340P-2EC 过流保护阈值，A
#define SKY_ARM_DM_CURRENT_FS_A         10.26f                   // 上述 DM43 驱动的相电流基准，A

#ifndef SKY_ARM_DM_OC_A
#define SKY_ARM_DM_OC_A SKY_ARM_DM_4310_OC_A
#endif
#define SKY_ARM_DM_OC_RATIO (SKY_ARM_DM_OC_A / SKY_ARM_DM_CURRENT_FS_A)

#ifndef SKY_ARM_DM_ID
#define SKY_ARM_DM_ID 2U  // 天空模式的 DM4310，0 跳过
#endif
#ifndef SKY_ARM_DM_DIR
#define SKY_ARM_DM_DIR
#endif

/* 绑定已按 MIT 模式使能的 DM4310，ID 为 0 时清除绑定。 */
void sky_dm_bind_enabled(BSP_CAN_Bus_e bus, uint32_t id);

/* 提供下一次达妙动作使用的位置反馈，单位 rad。 */
void sky_dm_update_position(float position_rad);

/* 写入天空达妙的过流保护寄存器，设置保存在驱动器 RAM。 */
BSP_CAN_Status_e sky_dm_write_overcurrent(BSP_CAN_Bus_e bus, uint32_t id);

/* 读取或修改 MIT 位置给定的推进速度，单位 rad/s。 */
float sky_dm_get_speed_limit(void);
void sky_dm_set_speed_limit(float speed_rad_s);

/* 在线调整 MIT Kp/Kd，Kd 保持为正。 */
void sky_dm_set_mit_gains(float kp, float kd);
/* 返回最近发送的位置给定，无给定为 NAN。 */
float sky_dm_reference_rad(void);

/* 返回转出或返回的绝对目标，单位 rad。 */
float sky_dm_target_rad(bool forward);

/* 按最新使能反馈判断角度误差。true 判直立，false 判水平，tolerance_rad 为允许误差。 */
bool sky_dm_at_target(bool forward, float tolerance_rad);

/* 确认达妙已有有效位置反馈，供转出前检查。 */
bool dm_init_angle(void);

/* 周期保持进入空闲时的反馈位置。 */
void sky_dm_hold_position(void);
/* 等待遥控时维持使能，输出零增益帧。 */
void sky_dm_standby(void);

/* 周期调用，转到并保持直立位置。 */
void dm_trun(void);

/* 返回并保持水平位置。 */
void dm_turnback(void);

/* 一级抬升相对机构零位的目标及允许误差，均为 rad。 */
bool first_lift_at_target(float angle_rad, float tolerance_rad);

/* ---------------- 天空 M3508 翻转 ---------------- */
#define SKY_ARM_M3508_CAN MOTOR_DJI_CAN
#ifndef SKY_ARM_M3508_ID
#define SKY_ARM_M3508_ID 5U  // CAN1 天空翻转 M3508，0 跳过
#endif
#ifndef SKY_ARM_M3508_DIR
#define SKY_ARM_M3508_DIR 1  // 正向翻转 90°
#endif
#define SKY_ARM_M3508_RATIO     (3591.0f / 187.0f)  // M3508 P19 减速比
#define SKY_ARM_M3508_LIMIT_RAW 12288.0f            // C620 电流指令幅值，对应 15 A

/* 初始化翻转电机，方向为 1 或 -1。 */
bool sky_flip_init(uint32_t id, int direction);

/* 每周期调用，step_delta 为本次有符号步数，每步 90°，传 0 保持目标。 */
void sky_flip_run(int32_t step_delta);
/* 周期回到翻转起始累计编码值，回位后保持。 */
void sky_flip_return(void);
/* 单次翻转调试入口，周期调用以保持首次请求的目标。 */
void m3508_turn(void);

/* ---------------- 大地 DM4340P 夹爪 ---------------- */
#define GROUND_CAN             MOTOR_DM_CAN  // 大地和球共用 DM4340P
#define GROUND_ID              0x01U         // DM4340P，MIT 模式
#define GROUND_DIR             (-1)          // 夹取方向，1 或 -1
#define GROUND_ZERO            1.35f         // 张开位置，rad
#define GROUND_MIN             (-1.2f)       // 夹取区间下界，rad
#define GROUND_MAX             GROUND_ZERO   // 夹取区间上界，rad
#define GROUND_MAX_SPEED       3.0f          // 开合轨迹速度，rad/s
#define GROUND_KP              100.0f        // MIT 位置增益，N·m/rad
#define GROUND_MIT_KD          5.0f          // MIT 速度阻尼，N·m·s/rad
#define GROUND_CMD_LIMIT_NM    6.0f          // 按反馈估算的指令扭矩限幅，N·m
#define GROUND_TRIP_NM         6.5f          // 大地反馈扭矩保护阈值，N·m
#define GROUND_TRIP_CONFIRM_MS 200U          // 大地反馈扭矩连续超限的确认时间，ms
#define GROUND_FEEDBACK_MS     20U           // 反馈有效时间，ms

typedef enum
{
    GROUND_GRIP_IDLE = 0,
    GROUND_GRIP_STARTING,
    GROUND_GRIP_APPROACH,
    GROUND_GRIP_POSITION_B,  // 保留枚举值，兼容已有调试显示
    GROUND_GRIP_HOLDING,     // 保持夹取位置
    GROUND_GRIP_OPENING,
    GROUND_GRIP_CLOSE_FAULT,  // 夹取保护，松开或主动停止后解除
    GROUND_GRIP_OPEN_FAULT    // 松开保护，夹取或主动停止后解除
} Ground_Grip_State_e;

extern Ground_Grip_State_e ground_grip_state;
extern BSP_CAN_Status_e ground_grip_can_status;

/* 常规控制和 HC04 共用的 MIT 位置给定，前馈为 0。 */
BSP_CAN_Status_e ground_dm_step(BSP_CAN_Bus_e bus, uint32_t id, const DM_Motor_msg *feedback,
                                float target, float speed, uint32_t elapsed_ms, float *reference);
BSP_CAN_Status_e ground_init(void);
void ground_dm_standby(void);
/* 交接时清除输出，发送成功后结束旧动作，维持使能。 */
BSP_CAN_Status_e ground_dm_pause(void);
/* 正数按速度夹取至 GROUND_DIR 对应的限位，负数松开，0 失能停止。速度单位 rad/s。 */
void ground_grip(float speed);
/* 自定义夹取停止位置，angle_rad 限制在 GROUND_MIN 到 GROUND_MAX，单位 rad。 */
void ground_grip_to(float speed, float angle_rad);
/* 周期发送 MIT 位置目标 GROUND_ZERO，保持张开。 */
void ground_release(void);

/* ---------------- 球夹爪：共用大地 DM4340P，开合角度单独标定 ---------------- */
#ifndef BALL_OPEN_RAD
#define BALL_OPEN_RAD 1.35f  // 张开角度，rad
#endif
#ifndef BALL_GRIP_RAD
#define BALL_GRIP_RAD (-7.5f)  // 夹取角度，rad
#endif
#define BALL_CLOSE_SPEED_RAD_S 6.0f  // 球夹爪合拢轨迹速度，rad/s
#define BALL_CMD_LIMIT_NM      5.0f  // 球夹爪估算指令扭矩限幅，N·m
#define BALL_TRIP_NM           5.0f  // 球夹爪反馈扭矩保护阈值，N·m
#define BALL_TRIP_CONFIRM_MS   100U  // 球夹爪反馈扭矩连续超限的确认时间，ms

/* 周期调用，true 夹取、false 张开。返回值表示角度配置有效，不表示到位。 */
bool ball_grip(bool close);

/* 根据反馈角度判断夹爪到位。目标和允许误差均为 rad，目标为电机反馈坐标。 */
bool grip_dm_at_target(float angle_rad, float tolerance_rad);
/* 获取有效夹爪反馈的角度（rad）和接收时间（ms）。 */
bool ground_grip_position(float *angle_rad, uint32_t *rx_ms);

/* 夹爪已进入夹取保持，且控制发送和当前反馈均有效。 */
bool ground_grip_holding(void);

/* torque、limit：N·m；比较扭矩绝对值，limit 为 0 时不触发。 */
bool grip_torque_check(float torque, float limit);

/* 最新夹爪反馈扭矩绝对值大于 limit_nm 时返回 true，单位 N·m。 */
bool grip_torque_exceeded(float limit_nm);

/* ---------------- 天空机械臂总初始化 ---------------- */
/* 注册反馈回调并启动 CAN 后调用。动作函数按 1~5 ms 周期调用。 */
void sky_init(void);
/* 主动停止天空机构时将夹爪、翻转和达妙输出置零。 */
BSP_CAN_Status_e sky_stop(void);

#endif /* ARM_CONTROL_H */
