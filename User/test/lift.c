#include "lift.h"

#include <math.h>

#include "arm_dm.h"
#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "main.h"

/* ---------------- 一级抬升：DM4340P MIT ---------------- */
static Arm_Dm_t lift_dm = { .bus = LIFT1_CAN, .id = LIFT1_ID };
volatile BSP_CAN_Status_e lift1_can_status;
static float lift1_hold_rad = NAN;

void first_lift_standby(void)
{
    arm_dm_standby(&lift_dm);
    lift1_can_status = lift_dm.status;
}

static void first_lift_position(float pos, bool hold)
{
    DM_Motor_msg feedback;
    if (!arm_dm_enabled(&lift_dm, &feedback))
    {
        lift1_can_status = lift_dm.status;
        return;
    }

    if (hold)
    {
        if (!isfinite(lift1_hold_rad))
        {
            lift1_hold_rad = feedback.position_rad;
        }
        pos = lift1_hold_rad;
    }
    const float speed = hold ? 0.0f : fmaxf(-LIFT1_SPEED_RAD_S, fminf(LIFT1_SPEED_RAD_S, pos - feedback.position_rad));
    lift1_can_status  = CAN_Motor_DM_MIT(LIFT1_CAN, LIFT1_ID, pos, speed,
                                         LIFT1_KP, LIFT1_KD, LIFT1_TORQUE_FF_NM);
}

void first_lift(float angle)
{
    lift1_hold_rad = NAN;
    first_lift_position(first_lift_target_rad(angle), false);
}

void first_lift_hold(void)
{
    first_lift_position(0.0f, true);
}

BSP_CAN_Status_e first_lift_stop(void)
{
    if (LIFT1_ID == 0U)
    {
        return BSP_CAN_OK;
    }
    return CAN_Motor_DM_MIT(LIFT1_CAN, LIFT1_ID, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

/* ---------------- 二级抬升：M3508 ---------------- */
#define LIFT2_POSITION_TOLERANCE_RPM 30    // 到位时允许的转子转速，rpm
#define LIFT2_POSITION_FEEDBACK_MS   100U  // 累计编码位置反馈有效时间，ms

typedef enum
{
    LIFT2_NEED_ZERO,
    LIFT2_ZEROING,
    LIFT2_ZEROED
} Lift2_State_e;

static DJI_Motor_t *lift_motor;
static Lift2_State_e lift_state;
static bool lift2_holding;
static int32_t lift_zero_ecd;
static uint32_t lift_rx_count;
static bool lift_over_current;
static uint32_t lift_over_since_ms;
static uint32_t lift_last_rx_ms;
static bool lift_speed_tuned;

static void lift_speed_pid_init(bool zeroing)
{
    PID_t *pid        = lift_motor->speed_pid;
    const float limit = zeroing ? LIFT2_ZERO_LIMIT_RAW : M3508_OUTPUT_MAX;

    /* 调参后沿用已设增益，寻零和定位仍用各自的电流限幅。 */
    if (lift_speed_tuned)
    {
        PID_Init(pid, PID_SPEED, pid->kp, pid->ki, pid->kd, limit, limit);
    }
    else if (zeroing)
    {
        PID_Init(pid, PID_SPEED, 10.0f, 0.5f, 0.5f, limit, limit);
    }
    else
    {
        PID_Init(pid, PID_SPEED, 10.0f, 0.0f, 0.5f, limit, 0.0f);
    }
}

DJI_Motor_t *second_lift_init_motor(uint8_t id)
{
    static DJI_Motor_t *const motors[] = {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    lift_motor       = NULL;
    lift_state       = LIFT2_NEED_ZERO;
    lift2_holding    = false;
    lift_speed_tuned = false;
    lift_rx_count    = 0U;
    if ((id >= 1U) && (id <= 8U))
    {
        lift_motor = motors[id - 1U];
        lift_speed_pid_init(false);
        PID_Init(lift_motor->angle_pid, PID_POSITION,
                 0.2f, 0.0f, 0.0f, 3000.0f, 0.0f);
        lift_motor->target_speed = 0;
    }
    return lift_motor;
}

void second_lift_init(void)
{
    const uint32_t id = LIFT2_ID;
    (void)second_lift_init_motor(id <= 8U ? (uint8_t)id : 0U);
}

void second_lift_set_speed_pid(float kp, float ki, float kd)
{
    if (lift_motor == NULL)
    {
        return;
    }
    lift_speed_tuned = true;
    PID_t *pid       = lift_motor->speed_pid;
    pid->kp          = kp;
    pid->ki          = ki;
    pid->kd          = kd;
    pid->max_iout    = pid->max_out;
    if (ki == 0.0f)
    {
        pid->iout = 0.0f;
    }
}

static void lift_cancel_zero(void)
{
    lift_state = LIFT2_NEED_ZERO;
    lift_speed_pid_init(false);
    lift_motor->target_speed = 0;
}

void second_lift_stop(void)
{
    lift2_holding = false;
    if (lift_motor == NULL)
    {
        return;
    }
    if (lift_state == LIFT2_ZEROING)
    {
        lift_cancel_zero();
    }
    PID_Clear(lift_motor->speed_pid);
    PID_Clear(lift_motor->angle_pid);
    DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, ZERO_OUTPUT);
}

void second_lift_hold(void)
{
    if (lift_state != LIFT2_ZEROED)
    {
        if (lift_state == LIFT2_ZEROING)
        {
            second_lift_stop();
        }
        return;
    }
    if (!lift2_holding)
    {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        lift_motor->target_ecd = lift_motor->total_ecd;
        __set_PRIMASK(mask);
        PID_Clear(lift_motor->speed_pid);
        PID_Clear(lift_motor->angle_pid);
        lift2_holding = true;
    }
    DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, ANGLE_CONTROL);
}

void second_lift(float angle)
{
    lift2_holding = false;
    if (lift_motor == NULL)
    {
        return;
    }
    if (lift_state == LIFT2_ZEROING)
    {
        lift_cancel_zero();
    }

    /* 原角度入口继续使用配置零位。 */
    const float ecd               = angle * LIFT2_DIR * LIFT2_RATIO * 8192.0f / 6.28318530718f;
    lift_motor->target_ecd        = LIFT2_ZERO + (int32_t)ecd;
    const DJI_Control_Mode_e mode = (lift_motor->first_receive == 0U) ? SPEED_CONTROL : ANGLE_CONTROL;
    DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, mode);
}

bool second_lift_position_ecd(int32_t target_ecd, uint32_t tolerance_ecd)
{
    if (lift_motor == NULL)
    {
        return false;
    }

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t count = lift_motor->feedback_count;
    const int32_t ecd    = lift_motor->total_ecd;
    const int16_t speed  = lift_motor->speed;
    __set_PRIMASK(mask);

    const uint32_t now = BSP_GetTickMs();
    if (count != lift_rx_count)
    {
        lift_rx_count   = count;
        lift_last_rx_ms = now;
    }
    if ((count == 0U) || (now - lift_last_rx_ms >= LIFT2_POSITION_FEEDBACK_MS))
    {
        second_lift_stop();
        return false;
    }

    lift_motor->target_ecd = target_ecd;
    DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, ANGLE_CONTROL);

    const int64_t error = (int64_t)target_ecd - ecd;
    return (error >= -(int64_t)tolerance_ecd) && (error <= (int64_t)tolerance_ecd) &&
           (speed >= -LIFT2_POSITION_TOLERANCE_RPM) && (speed <= LIFT2_POSITION_TOLERANCE_RPM);
}

static bool lift_find_zero(float home_rpm)
{
    /* 从同一帧取得电流和编码值，正常反馈到达前保持零输出。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool received   = (lift_motor->first_receive != 0U);
    const uint32_t count  = lift_motor->feedback_count;
    const int16_t current = lift_motor->current;
    const int32_t ecd     = lift_motor->total_ecd;
    __set_PRIMASK(mask);
    if (!received)
    {
        DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, ZERO_OUTPUT);
        return false;
    }

    const uint32_t now = BSP_GetTickMs();
    if (lift_state != LIFT2_ZEROING)
    {
        lift_state        = LIFT2_ZEROING;
        lift_rx_count     = count;
        lift_last_rx_ms   = now;
        lift_over_current = false;
        lift_speed_pid_init(true);
        PID_Clear(lift_motor->angle_pid);
    }

    /* 两个控制周期可读到同一反馈。仅用新帧确认，长时间断帧后重新计时。 */
    if (now - lift_last_rx_ms >= LIFT2_ZERO_CONFIRM_MS)
    {
        lift_over_current = false;
    }
    if (count != lift_rx_count)
    {
        lift_rx_count              = count;
        lift_last_rx_ms            = now;
        const int32_t home_current = (home_rpm < 0.0f) ? -current : current;
        if (home_current <= LIFT2_ZERO_CURRENT_RAW)
        {
            lift_over_current = false;
        }
        else if (!lift_over_current)
        {
            lift_over_current  = true;
            lift_over_since_ms = now;
        }
        else if (now - lift_over_since_ms >= LIFT2_ZERO_CONFIRM_MS)
        {
            lift_zero_ecd = ecd;
            lift_state    = LIFT2_ZEROED;
            lift_speed_pid_init(false);
            lift_motor->target_speed = 0;
            DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, ZERO_OUTPUT);
            return true;
        }
    }

    if (now - lift_last_rx_ms >= LIFT2_POSITION_FEEDBACK_MS)
    {
        DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, ZERO_OUTPUT);
        return false;
    }

    lift_motor->target_speed = (int16_t)(home_rpm * LIFT2_RATIO);
    DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, SPEED_CONTROL);
    return false;
}

bool second_lift_home_position_ecd(float home_rpm, int32_t offset_ecd, uint32_t tolerance_ecd)
{
    if (lift_motor == NULL)
    {
        return false;
    }
    if (lift_state != LIFT2_ZEROED)
    {
        /* 确认零点后先停止寻零，下一周期再发离开挡块的目标。 */
        (void)lift_find_zero(home_rpm);
        return false;
    }

    const int64_t target = (int64_t)lift_zero_ecd + offset_ecd;
    if ((target < INT32_MIN) || (target > INT32_MAX))
    {
        second_lift_stop();
        return false;
    }
    return second_lift_position_ecd((int32_t)target, tolerance_ecd);
}

bool second_lift_run(Lift2_Level_e level, int32_t target_ecd)
{
    if (lift_motor == NULL)
    {
        return false;
    }

    switch (level)
    {
        case LIFT2_LEVEL_1:
            target_ecd = 0;
            break;
        case LIFT2_LEVEL_2:
        case LIFT2_LEVEL_3:
            break;
        default:
            return false;
    }

    if (target_ecd < 0)
    {
        return false;
    }
    if (lift_state != LIFT2_ZEROED)
    {
        /* 确认零点的周期只停止寻零输出，其他档位从下一周期开始定位。 */
        const bool zeroed = lift_find_zero(LIFT2_ZERO_RPM);
        return zeroed && (level == LIFT2_LEVEL_1);
    }

    const int64_t target = (int64_t)lift_zero_ecd + target_ecd;
    if (target > INT32_MAX)
    {
        return false;
    }

    lift2_holding          = false;
    lift_motor->target_ecd = (int32_t)target;
    DJI_CAN_Send_Motor(LIFT_CAN, lift_motor, ANGLE_CONTROL);
    return true;
}

bool second_lift_1(void)
{
    return second_lift_run(LIFT2_LEVEL_1, 0);
}

bool second_lift_2(int32_t target_ecd)
{
    return second_lift_run(LIFT2_LEVEL_2, target_ecd);
}

bool second_lift_3(int32_t target_ecd)
{
    return second_lift_run(LIFT2_LEVEL_3, target_ecd);
}

/* ---------------- 抬升总初始化 ---------------- */
BSP_CAN_Status_e lift_init(void)
{
    lift1_hold_rad = NAN;
    second_lift_init();
    lift1_can_status = arm_dm_init(&lift_dm);
    if (lift1_can_status == BSP_CAN_BUSY)
    {
        BSP_DelayMs(5U);
        lift1_can_status = arm_dm_init(&lift_dm);
    }
    return lift1_can_status;
}
