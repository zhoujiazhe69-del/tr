#include "Arm_control.h"

#include <math.h>
#include <string.h>

#include "arm_dm.h"
#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "lift.h"
#include "main.h"

/* ---------------- 达妙反馈判断 ---------------- */
static bool dm_read_enabled_feedback(BSP_CAN_Bus_e bus, uint32_t id, uint32_t timeout_ms, DM_Motor_msg *feedback)
{
    return (id != 0U) && DM_Motor_Get_Feedback(bus, id, feedback) && (feedback->ERR == 1U) &&
           (BSP_GetTickMs() - feedback->rx_ms < timeout_ms);
}

static bool dm_at_target(BSP_CAN_Bus_e bus, uint32_t id, uint32_t timeout_ms,
                         float angle_rad, float tolerance_rad)
{
    DM_Motor_msg feedback;
    return isfinite(angle_rad) && isfinite(tolerance_rad) && (tolerance_rad >= 0.0f) &&
           dm_read_enabled_feedback(bus, id, timeout_ms, &feedback) &&
           (fabsf(feedback.position_rad - angle_rad) <= tolerance_rad);
}

/* ---------------- 天空 M2006 夹爪 ---------------- */
typedef struct
{
    int32_t ecd;
    int16_t current;
    uint32_t count;
} Claw_Feedback_t;

typedef enum
{
    CLAW_IDLE,
    CLAW_CLOSING,
    CLAW_GRIPPED,
    CLAW_TRAVEL_LIMIT,
    CLAW_NEED_ZERO,
    CLAW_ZEROING
} Claw_Phase_e;

typedef struct
{
    bool ready;
    int32_t min_ecd;
    int32_t max_ecd;
    uint32_t since_ms;
    uint32_t last_ms;
} Claw_Still_t;

static DJI_Motor_t *sky_motor;
static Claw_Phase_e claw_phase;
static uint32_t claw_rx_count;
static int32_t claw_zero_ecd;
static Claw_Still_t claw_still;
static bool claw_over_current;
static uint32_t claw_over_since_ms;
Sky_Grip_State_e sky_grip_state;

static void claw_pid_init(void)
{
    /* 接触挡块后靠积分提高夹紧电流。 */
    PID_Init(sky_motor->speed_pid, PID_SPEED, 5.0f, 0.5f, 0.0f,
             SKY_HOME_LIMIT_MA, SKY_HOME_LIMIT_MA);
}

void sky_grip_init(void)
{
    static DJI_Motor_t *const motors[] = {
        &motor_2006.ID1, &motor_2006.ID2, &motor_2006.ID3, &motor_2006.ID4,
        &motor_2006.ID5, &motor_2006.ID6, &motor_2006.ID7, &motor_2006.ID8
    };
    const uint32_t id = SKY_ID;

    if ((id < 1U) || (id > 8U))
    {
        return;
    }

    sky_motor      = motors[id - 1U];
    claw_phase     = CLAW_NEED_ZERO;
    sky_grip_state = SKY_GRIP_IDLE;
    claw_pid_init();
    sky_motor->target_speed = 0;
    DJI_CAN_Send_Motor(SKY_CAN, sky_motor, ZERO_OUTPUT);
}

/* 在临界区读取同一帧的位置和电流。 */
static Claw_Feedback_t claw_read_feedback(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Claw_Feedback_t feedback = {
        .ecd     = sky_motor->total_ecd,
        .current = sky_motor->current,
        .count   = sky_motor->feedback_count
    };
    __set_PRIMASK(mask);
    return feedback;
}

static bool claw_zero_current_confirmed(int16_t current)
{
    if (current <= SKY_ZERO_CURRENT_MA)
    {
        claw_over_current = false;
        return false;
    }

    uint32_t now = BSP_GetTickMs();
    if (!claw_over_current)
    {
        claw_over_current  = true;
        claw_over_since_ms = now;
    }
    return (now - claw_over_since_ms) >= SKY_ZERO_CONFIRM_MS;
}

static bool claw_close_still(int32_t ecd)
{
    const uint32_t now    = BSP_GetTickMs();
    const int32_t min_ecd = (ecd < claw_still.min_ecd) ? ecd : claw_still.min_ecd;
    const int32_t max_ecd = (ecd > claw_still.max_ecd) ? ecd : claw_still.max_ecd;
    if (!claw_still.ready || (now - claw_still.last_ms >= SKY_CLOSE_FEEDBACK_MS) ||
        ((int64_t)max_ecd - min_ecd > SKY_CLOSE_STILL_ECD))
    {
        claw_still.ready    = true;
        claw_still.min_ecd  = ecd;
        claw_still.max_ecd  = ecd;
        claw_still.since_ms = now;
    }
    else
    {
        claw_still.min_ecd = min_ecd;
        claw_still.max_ecd = max_ecd;
    }
    claw_still.last_ms = now;
    return (now - claw_still.since_ms) >= SKY_CLOSE_STILL_MS;
}

static void claw_close_update(void)
{
    const Claw_Feedback_t feedback = claw_read_feedback();
    if (feedback.count == claw_rx_count)
    {
        return;
    }
    claw_rx_count = feedback.count;

    const int64_t travel = (int64_t)claw_zero_ecd - feedback.ecd;
    if (travel >= SKY_HOME_MAX_TRAVEL_ECD)
    {
        claw_phase = CLAW_TRAVEL_LIMIT;
        return;
    }

    if ((claw_phase == CLAW_CLOSING) && claw_close_still(feedback.ecd) &&
        (travel > SKY_CLOSE_STILL_ECD))
    {
        claw_phase = CLAW_GRIPPED;
        /* 确认夹紧后保留速度环积分，降低电流限幅。 */
        sky_motor->speed_pid->max_out  = SKY_HOLD_LIMIT_MA;
        sky_motor->speed_pid->max_iout = SKY_HOLD_LIMIT_MA;
    }
}

static bool claw_close(float rpm)
{
    if (sky_motor == NULL)
    {
        return false;
    }

    if ((claw_phase == CLAW_NEED_ZERO) || (claw_phase == CLAW_ZEROING))
    {
        (void)sky_grip_confirm_zero();
        return false;
    }

    if (claw_phase == CLAW_IDLE)
    {
        claw_phase       = CLAW_CLOSING;
        claw_still.ready = false;
        claw_pid_init();
    }

    if ((claw_phase == CLAW_CLOSING) || (claw_phase == CLAW_GRIPPED))
    {
        claw_close_update();
    }

    if (claw_phase == CLAW_TRAVEL_LIMIT)
    {
        sky_grip_state          = SKY_GRIP_HOME_FAULT;
        sky_motor->target_speed = 0;
        DJI_CAN_Send_Motor(SKY_CAN, sky_motor, ZERO_OUTPUT);
        return false;
    }

    const bool gripped      = (claw_phase == CLAW_GRIPPED);
    sky_grip_state          = gripped ? SKY_GRIP_HOLDING : SKY_GRIP_HOMING;
    sky_motor->target_speed = (int16_t)(rpm * SKY_RATIO);
    DJI_CAN_Send_Motor(SKY_CAN, sky_motor, SPEED_CONTROL);
    return gripped;
}

bool sky_home(void)
{
    return claw_close(SKY_HOME_RPM);
}

bool sky_grip_confirm_zero(void)
{
    if ((sky_motor == NULL) || (claw_phase == CLAW_TRAVEL_LIMIT))
    {
        return false;
    }

    if (claw_phase == CLAW_NEED_ZERO)
    {
        claw_pid_init();
        claw_rx_count     = claw_read_feedback().count;
        claw_phase        = CLAW_ZEROING;
        claw_over_current = false;
    }
    else if (claw_phase == CLAW_ZEROING)
    {
        Claw_Feedback_t feedback = claw_read_feedback();
        if (feedback.count != claw_rx_count)
        {
            claw_rx_count = feedback.count;
            if (claw_zero_current_confirmed(feedback.current))
            {
                claw_zero_ecd           = feedback.ecd;
                claw_phase              = CLAW_IDLE;
                sky_grip_state          = SKY_GRIP_HOME_HOLD;
                sky_motor->target_speed = 0;
                DJI_CAN_Send_Motor(SKY_CAN, sky_motor, ZERO_OUTPUT);
                return true;
            }
        }
        else
        {
            claw_over_current = false;
        }
    }
    else
    {
        return claw_phase == CLAW_IDLE;
    }

    sky_grip_state          = SKY_GRIP_OPENING;
    sky_motor->target_speed = (int16_t)(SKY_ZERO_RPM * SKY_RATIO);
    DJI_CAN_Send_Motor(SKY_CAN, sky_motor, SPEED_CONTROL);
    return false;
}

void sky_release(void)
{
    if ((claw_phase == CLAW_CLOSING) || (claw_phase == CLAW_GRIPPED) ||
        ((claw_phase == CLAW_IDLE) && (sky_grip_state != SKY_GRIP_HOME_HOLD)))
    {
        sky_grip_init();
    }
    (void)sky_grip_confirm_zero();
}

void sky_grip(float speed)
{
    if (sky_motor == NULL)
    {
        return;
    }

    if (claw_phase == CLAW_TRAVEL_LIMIT)
    {
        DJI_CAN_Send_Motor(SKY_CAN, sky_motor, ZERO_OUTPUT);
        return;
    }

    if (!isfinite(speed) || (speed == 0.0f))
    {
        if (sky_grip_state != SKY_GRIP_IDLE)
        {
            PID_Clear(sky_motor->speed_pid);
        }
        if (claw_phase == CLAW_ZEROING)
        {
            claw_phase = CLAW_NEED_ZERO;
        }
        else if (claw_phase != CLAW_NEED_ZERO)
        {
            claw_phase = CLAW_IDLE;
        }
        sky_grip_state          = SKY_GRIP_IDLE;
        sky_motor->target_speed = 0;
        DJI_CAN_Send_Motor(SKY_CAN, sky_motor, ZERO_OUTPUT);
        return;
    }

    if (speed < 0.0f)
    {
        sky_release();
        return;
    }

    /* 正的速度幅值换算为输出轴 rpm，沿累计编码值减小方向夹取。 */
    float rpm = speed * 60.0f / 6.28318530718f;
    (void)claw_close(-fminf(rpm, SKY_MAX_RPM));
}

/* ---------------- 天空达妙旋转 ---------------- */
#define SKY_ARM_DM_APPROACH_GAIN 6.0f  // 末段速度给定与实际剩余角度之比，1/s
#define SKY_ARM_DM_FEEDBACK_MS   100U  // 超时后清除位置和重力给定

typedef enum
{
    SKY_DM_HOLD,
    SKY_DM_FORWARD,
    SKY_DM_BACK
} Sky_Dm_Request_e;

static Arm_Dm_t sky_dm = {
    .bus = SKY_ARM_DM_CAN, .id = SKY_ARM_DM_ID, .set_protection = sky_dm_write_overcurrent
};
static BSP_CAN_Bus_e dm_bus;
static uint32_t dm_id;
static float dm_speed_limit = SKY_ARM_DM_MAX_RAD_S;
static float dm_kp          = SKY_ARM_DM_MIT_KP;
static float dm_kd          = SKY_ARM_DM_MIT_KD;
static float dm_pos_sample  = NAN;
static float dm_ref_rad     = NAN;
static uint32_t dm_ref_ms;
static Sky_Dm_Request_e dm_request;
static bool dm_pos_ready;
static bool sky_dm_managed;

void sky_dm_bind_enabled(BSP_CAN_Bus_e bus, uint32_t id)
{
    sky_dm_managed = false;
    dm_bus         = bus;
    dm_id          = 0U;
    dm_pos_sample  = NAN;
    dm_ref_rad     = NAN;
    dm_pos_ready   = false;
    if ((id != 0U) && (DM_Motor_Set_Config(bus, id, DM_Motor_Get_Config(DM4310_ID)) == BSP_CAN_OK))
    {
        dm_id = id;
    }
}

void sky_dm_update_position(float position_rad)
{
    dm_pos_sample = position_rad;
}

BSP_CAN_Status_e sky_dm_write_overcurrent(BSP_CAN_Bus_e bus, uint32_t id)
{
    const float threshold = SKY_ARM_DM_OC_RATIO;
    if (!(threshold > 0.0f && threshold < 1.0f))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    uint32_t value;
    memcpy(&value, &threshold, sizeof(value));
    return CAN_Motor_DM_Write_Reg(bus, id, DM_REG_OC_VALUE, value);
}

float sky_dm_get_speed_limit(void)
{
    return dm_speed_limit;
}

void sky_dm_set_speed_limit(float speed_rad_s)
{
    if (isfinite(speed_rad_s) && (speed_rad_s > 0.0f))
    {
        dm_speed_limit = speed_rad_s;
    }
}

void sky_dm_set_mit_gains(float kp, float kd)
{
    if (isfinite(kp) && (kp >= 0.0f) && (kp <= 500.0f) &&
        isfinite(kd) && (kd > 0.0f) && (kd <= 5.0f))
    {
        dm_kp = kp;
        dm_kd = kd;
    }
}

float sky_dm_reference_rad(void)
{
    return dm_ref_rad;
}

static void sky_dm_init(void)
{
    sky_dm_bind_enabled(SKY_ARM_DM_CAN, 0U);
    sky_dm_managed = true;
    sky_dm.range   = DM_Motor_Get_Config(DM4310_ID);
    (void)arm_dm_init(&sky_dm);
    dm_id = SKY_ARM_DM_ID;
}

static bool sky_dm_configured(void)
{
    return (dm_id != 0U) && (!sky_dm_managed || arm_dm_prepare(&sky_dm));
}

void sky_dm_standby(void)
{
    dm_ref_rad   = NAN;
    dm_pos_ready = false;
    if (sky_dm_managed)
    {
        arm_dm_standby(&sky_dm);
    }
}

static float sky_dm_read_position(void)
{
    const float pos = dm_pos_sample;
    dm_pos_sample   = NAN;
    if (isfinite(pos))
    {
        return pos;
    }

    DM_Motor_msg feedback;
    if (dm_read_enabled_feedback(dm_bus, dm_id, SKY_ARM_DM_FEEDBACK_MS, &feedback))
    {
        return feedback.position_rad;
    }
    return pos;
}

bool dm_init_angle(void)
{
    if (dm_id == 0U)
    {
        return false;
    }
    if (dm_pos_ready)
    {
        return true;
    }

    dm_pos_ready = isfinite(sky_dm_read_position());
    return dm_pos_ready;
}

static float sky_dm_target_rad(bool forward)
{
    return forward ? SKY_ARM_DM_UPRIGHT_RAD : SKY_ARM_DM_HORIZONTAL_RAD;
}

bool sky_dm_at_target(bool forward, float tolerance_rad)
{
    return dm_at_target(dm_bus, dm_id, SKY_ARM_DM_FEEDBACK_MS, sky_dm_target_rad(forward), tolerance_rad);
}

static void sky_dm_run(Sky_Dm_Request_e request)
{
    if (!sky_dm_configured())
    {
        return;
    }

    const float pos = sky_dm_read_position();
    if (!isfinite(pos))
    {
        dm_ref_rad   = NAN;
        dm_pos_ready = false;
        if (sky_dm_managed)
        {
            arm_dm_standby(&sky_dm);
        }
        else
        {
            (void)CAN_Motor_DM_MIT(dm_bus, dm_id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        return;
    }

    const uint32_t now = BSP_GetTickMs();
    dm_pos_ready       = true;
    if (!isfinite(dm_ref_rad) || (dm_request != request))
    {
        dm_ref_rad = pos;
        dm_ref_ms  = now;
        dm_request = request;
    }

    float reference = dm_ref_rad;
    float speed     = 0.0f;
    if (request != SKY_DM_HOLD)
    {
        const float target      = sky_dm_target_rad(request == SKY_DM_FORWARD);
        const float remaining   = target - reference;
        const float speed_limit = sky_dm_get_speed_limit();
        const float step        = speed_limit * (float)(now - dm_ref_ms) * 0.001f;
        reference               = (fabsf(remaining) <= step) ? target : reference + copysignf(step, remaining);
        /* 限制给定领先反馈的幅度，接近终点时仍跟踪实际目标。 */
        reference = fmaxf(pos - SKY_ARM_DM_MAX_ERROR_RAD,
                          fminf(pos + SKY_ARM_DM_MAX_ERROR_RAD, reference));
        if (reference != target)
        {
            /* 用实际剩余角度收低速度给定，减小端点附近的冲击。 */
            speed = fmaxf(-speed_limit, fminf(speed_limit, SKY_ARM_DM_APPROACH_GAIN * (target - pos)));
        }
    }

    /* 上抬、下放和保持都按反馈角度补偿，行程外沿用端点力矩。 */
    const float gravity_pos = fmaxf(SKY_ARM_DM_HORIZONTAL_RAD, fminf(pos, SKY_ARM_DM_UPRIGHT_RAD));
    const float gravity     = SKY_ARM_DM_GRAVITY_OFFSET_NM +
                          SKY_ARM_DM_GRAVITY_AMPLITUDE_NM * cosf(gravity_pos - SKY_ARM_DM_HORIZONTAL_RAD);
    if (CAN_Motor_DM_MIT(dm_bus, dm_id, reference, speed, dm_kp, dm_kd, gravity) == BSP_CAN_OK)
    {
        dm_ref_rad = reference;
        dm_ref_ms  = now;
    }
}

void sky_dm_hold_position(void)
{
    sky_dm_run(SKY_DM_HOLD);
}

void dm_trun(void)
{
    sky_dm_run(SKY_DM_FORWARD);
}

void dm_turnback(void)
{
    sky_dm_run(SKY_DM_BACK);
}

/* ---------------- 一级抬升达妙到位判断 ---------------- */
bool first_lift_at_target(float angle_rad, float tolerance_rad)
{
    return dm_at_target(LIFT1_CAN, LIFT1_ID, ARM_DM_FEEDBACK_MS,
                        first_lift_target_rad(angle_rad), tolerance_rad);
}

/* ---------------- 天空 M3508 翻转 ---------------- */
#define SKY_ARM_M3508_MAX_RPM 30.0f  // 翻转调试的输出轴速度上限，rpm

static DJI_Motor_t *flip_motor;
static bool flip_origin_set;
static int32_t flip_origin_ecd;
static int32_t flip_steps;
static int flip_dir;

static bool sky_flip_init(uint32_t id, int direction)
{
    static DJI_Motor_t *const flip_motors[] = {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    flip_motor      = NULL;
    flip_origin_set = false;
    flip_origin_ecd = 0;
    flip_steps      = 0;
    if ((id < 1U) || (id > 8U) || (id == SKY_ID) ||
        ((direction != -1) && (direction != 1)))
    {
        return false;
    }
    flip_motor = flip_motors[id - 1U];
    flip_dir   = direction;
    PID_Init(flip_motor->speed_pid, PID_SPEED,
             10.0f, 0.0f, 0.5f, SKY_ARM_M3508_LIMIT_RAW, 0.0f);
    PID_Init(flip_motor->angle_pid, PID_POSITION,
             0.2f, 0.0f, 0.0f, SKY_ARM_M3508_MAX_RPM * SKY_ARM_M3508_RATIO, 0.0f);
    return true;
}

void sky_flip_run(int32_t step_delta)
{
    if (flip_motor == NULL)
    {
        return;
    }

    /* 每步对应输出轴四分之一圈，等待首帧期间也累计请求。 */
    const int32_t step = flip_dir * (int32_t)(2048.0f * SKY_ARM_M3508_RATIO + 0.5f);
    if (step_delta != 0)
    {
        const int64_t next_steps  = (int64_t)flip_steps + step_delta;
        const int64_t next_target = flip_origin_ecd + next_steps * step;
        if ((next_target >= INT32_MIN) && (next_target <= INT32_MAX))
        {
            flip_steps = (int32_t)next_steps;
        }
    }
    if ((flip_steps == 0) && !flip_origin_set)
    {
        return;
    }

    if (!flip_origin_set)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        const bool received = flip_motor->first_receive != 0U;
        const int32_t ecd   = flip_motor->total_ecd;
        __set_PRIMASK(mask);
        if (!received)
        {
            DJI_CAN_Send_Motor(SKY_ARM_M3508_CAN, flip_motor, ZERO_OUTPUT);
            return;
        }
        flip_origin_ecd = ecd;
        flip_origin_set = true;
    }

    const int64_t target = flip_origin_ecd + (int64_t)flip_steps * step;
    if ((target < INT32_MIN) || (target > INT32_MAX))
    {
        DJI_CAN_Send_Motor(SKY_ARM_M3508_CAN, flip_motor, ZERO_OUTPUT);
        return;
    }
    flip_motor->target_ecd = (int32_t)target;
    DJI_CAN_Send_Motor(SKY_ARM_M3508_CAN, flip_motor, ANGLE_CONTROL);
}

static void sky_flip_zero_output(void)
{
    PID_Clear(flip_motor->speed_pid);
    PID_Clear(flip_motor->angle_pid);
    DJI_CAN_Send_Motor(SKY_ARM_M3508_CAN, flip_motor, ZERO_OUTPUT);
}

void sky_flip_pause(void)
{
    if (flip_origin_set)
    {
        sky_flip_zero_output();
    }
}

void sky_flip_return(void)
{
    if (flip_origin_set)
    {
        flip_steps = 0;
        sky_flip_run(0);
    }
}

/* ---------------- 大地 DM4340P 夹爪 ---------------- */
static Arm_Dm_t ground_dm = { .bus = GROUND_CAN, .id = GROUND_ID };
static bool ground_on;
static float ground_ref_rad;
static uint32_t ground_ref_ms;
static Ground_Grip_State_e ground_over_torque_fault;
static uint32_t ground_over_torque_since_ms;
static uint32_t ground_over_torque_rx_ms;

Ground_Grip_State_e ground_grip_state;
BSP_CAN_Status_e ground_grip_can_status;

static void ground_neutral(void)
{
    ground_over_torque_fault = GROUND_GRIP_IDLE;
    ground_grip_can_status   = CAN_Motor_DM_MIT(GROUND_CAN, GROUND_ID, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

BSP_CAN_Status_e ground_init(void)
{
    ground_grip_state        = GROUND_GRIP_IDLE;
    ground_over_torque_fault = GROUND_GRIP_IDLE;
    ground_grip_can_status   = arm_dm_init(&ground_dm);
    ground_on                = true;  // 配置失败由周期函数续发，显式停机才清除此标志。
    return ground_grip_can_status;
}

void ground_dm_standby(void)
{
    ground_over_torque_fault = GROUND_GRIP_IDLE;
    arm_dm_standby(&ground_dm);
    ground_grip_can_status = ground_dm.status;
}

BSP_CAN_Status_e ground_dm_pause(void)
{
    ground_neutral();
    if (ground_grip_can_status == BSP_CAN_OK)
    {
        ground_grip_state = GROUND_GRIP_IDLE;
    }
    return ground_grip_can_status;
}

bool grip_torque_check(float torque, float limit)
{
    return (limit > 0.0f) && (fabsf(torque) > limit);
}

/* 停止后先重新使能，下一周期再发送动作目标。 */
static bool ground_ready(void)
{
    if (!arm_dm_prepare(&ground_dm))
    {
        ground_grip_can_status = ground_dm.status;
        return false;
    }
    if (ground_on)
    {
        return true;
    }

    ground_grip_state = GROUND_GRIP_STARTING;
    ground_neutral();
    if (ground_grip_can_status != BSP_CAN_OK)
    {
        return false;
    }
    ground_grip_can_status = DM_Start(GROUND_CAN, DM_Mode_MIT, GROUND_ID);
    ground_on              = (ground_grip_can_status == BSP_CAN_OK);
    return false;
}

static bool ground_closing(void)
{
    return (ground_grip_state == GROUND_GRIP_APPROACH) ||
           (ground_grip_state == GROUND_GRIP_HOLDING);
}

static bool ground_read_feedback(DM_Motor_msg *feedback)
{
    return dm_read_enabled_feedback(GROUND_CAN, GROUND_ID, GROUND_FEEDBACK_MS, feedback) &&
           isfinite(feedback->position_rad) && isfinite(feedback->speed_rad_s) &&
           isfinite(feedback->torque_nm);
}

bool grip_dm_at_target(float angle_rad, float tolerance_rad)
{
    return dm_at_target(GROUND_CAN, GROUND_ID, GROUND_FEEDBACK_MS, angle_rad, tolerance_rad);
}

bool ground_grip_position(float *angle_rad, uint32_t *rx_ms)
{
    DM_Motor_msg feedback;
    if ((angle_rad == NULL) || (rx_ms == NULL) ||
        !dm_read_enabled_feedback(GROUND_CAN, GROUND_ID, GROUND_FEEDBACK_MS, &feedback) ||
        !isfinite(feedback.position_rad))
    {
        return false;
    }
    *angle_rad = feedback.position_rad;
    *rx_ms     = feedback.rx_ms;
    return true;
}

bool grip_torque_exceeded(float limit_nm)
{
    DM_Motor_msg feedback;
    return ground_read_feedback(&feedback) && grip_torque_check(feedback.torque_nm, limit_nm);
}

bool ground_grip_holding(void)
{
    DM_Motor_msg feedback;
    return (ground_grip_state == GROUND_GRIP_HOLDING) &&
           (ground_grip_can_status == BSP_CAN_OK) && ground_read_feedback(&feedback);
}

/* 持续过扭矩锁定当前方向。反馈暂时不可用时暂停，恢复后从当前位置继续。 */
static bool ground_check_feedback(DM_Motor_msg *feedback, Ground_Grip_State_e fault,
                                  float trip_nm, uint32_t confirm_ms)
{
    if (ground_grip_state == fault)
    {
        ground_neutral();
        return false;
    }

    if (!ground_read_feedback(feedback))
    {
        if ((ground_grip_state != GROUND_GRIP_CLOSE_FAULT) &&
            (ground_grip_state != GROUND_GRIP_OPEN_FAULT))
        {
            ground_grip_state = GROUND_GRIP_STARTING;
        }
        ground_dm_standby();
        return false;
    }

    if (!grip_torque_check(feedback->torque_nm, trip_nm))
    {
        ground_over_torque_fault = GROUND_GRIP_IDLE;
        return true;
    }

    /* 按反馈接收时间累计。换向、反馈间隔过长时重新计时。 */
    const uint32_t rx_ms = feedback->rx_ms;
    if ((ground_over_torque_fault != fault) ||
        (rx_ms - ground_over_torque_rx_ms >= GROUND_FEEDBACK_MS))
    {
        ground_over_torque_fault    = fault;
        ground_over_torque_since_ms = rx_ms;
    }
    ground_over_torque_rx_ms = rx_ms;
    if (rx_ms - ground_over_torque_since_ms < confirm_ms)
    {
        return true;
    }

    ground_grip_state = fault;
    ground_neutral();
    return false;
}

static BSP_CAN_Status_e gripper_dm_step(BSP_CAN_Bus_e bus, uint32_t id, const DM_Motor_msg *feedback,
                                        float target, float speed, float max_speed, float torque_limit_nm,
                                        uint32_t elapsed_ms, float *reference)
{
    if ((feedback == NULL) || (reference == NULL) || !isfinite(*reference) ||
        !isfinite(target) || !isfinite(speed) ||
        !isfinite(feedback->position_rad) || !isfinite(feedback->speed_rad_s))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    const float pos       = feedback->position_rad;
    const float vel       = feedback->speed_rad_s;
    const float limit     = fminf(fabsf(speed), max_speed);
    const float step      = limit * (float)elapsed_ms * 0.001f;
    const float remaining = target - *reference;

    /* 剩余行程不足一步或反馈已越过目标时，直接给目标位置和零速度。 */
    const bool at_end = (fabsf(remaining) <= step) || (remaining * (target - pos) <= 0.0f);
    float next        = at_end ? target : *reference + copysignf(step, remaining);
    float velocity    = at_end ? 0.0f : copysignf(limit, remaining);

    /* 固定增益，限制给定与反馈的差值，避免堵转时继续累积位置差。
     * DM4340P 量程下，位置、速度截断和零前馈编码合计误差小于 0.06 N·m。 */
    const float budget = torque_limit_nm - 0.06f;
    const float torque = GROUND_KP * fabsf(next - pos) + GROUND_MIT_KD * fabsf(velocity - vel);
    if (torque > budget)
    {
        const float scale = budget / torque;
        next              = pos + (next - pos) * scale;
        velocity          = vel + (velocity - vel) * scale;
    }

    /* 被外力推至超速时，不跟随反馈发出越限速度。 */
    if (fabsf(velocity) > max_speed)
    {
        velocity = copysignf(max_speed, velocity);
        next     = pos;
        if (GROUND_MIT_KD * fabsf(velocity - vel) > budget)
        {
            return CAN_Motor_DM_MIT(bus, id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
    }

    const BSP_CAN_Status_e result = CAN_Motor_DM_MIT(bus, id, next, velocity, GROUND_KP, GROUND_MIT_KD, 0.0f);
    if (result == BSP_CAN_OK)
    {
        *reference = next;
    }
    return result;
}

BSP_CAN_Status_e ground_dm_step(BSP_CAN_Bus_e bus, uint32_t id, const DM_Motor_msg *feedback,
                                float target, float speed, uint32_t elapsed_ms, float *reference)
{
    return gripper_dm_step(bus, id, feedback, target, speed, GROUND_MAX_SPEED, GROUND_CMD_LIMIT_NM,
                           elapsed_ms, reference);
}

static void ground_move(const DM_Motor_msg *feedback, float target, float speed, float max_speed,
                        float torque_limit_nm, bool opening)
{
    const uint32_t now     = BSP_GetTickMs();
    const bool same_action = opening ? (ground_grip_state == GROUND_GRIP_OPENING) : ground_closing();

    /* 开合换向或控制中断后，从实际位置重新规划。 */
    if (!same_action || (now - ground_ref_ms >= GROUND_FEEDBACK_MS))
    {
        ground_ref_rad = feedback->position_rad;
        ground_ref_ms  = now;
    }

    ground_grip_can_status = gripper_dm_step(GROUND_CAN, GROUND_ID, feedback, target, speed, max_speed,
                                             torque_limit_nm, now - ground_ref_ms, &ground_ref_rad);
    ground_ref_ms          = now;
    if (ground_grip_can_status != BSP_CAN_OK)
    {
        return;
    }

    if (opening)
    {
        ground_grip_state = GROUND_GRIP_OPENING;
    }
    else if (ground_ref_rad == target)
    {
        ground_grip_state = GROUND_GRIP_HOLDING;
    }
    else
    {
        ground_grip_state = GROUND_GRIP_APPROACH;
    }
}

void ground_release(void)
{
    DM_Motor_msg feedback;
    if (ground_ready() &&
        ground_check_feedback(&feedback, GROUND_GRIP_OPEN_FAULT, GROUND_TRIP_NM, GROUND_TRIP_CONFIRM_MS))
    {
        ground_move(&feedback, GROUND_ZERO, GROUND_MAX_SPEED, GROUND_MAX_SPEED, GROUND_CMD_LIMIT_NM, true);
    }
}

bool ball_grip(bool close)
{
    const DM_MIT_Config_t *config = DM_Motor_Get_Config(GROUND_ID);
    /* 球模式单独标定开合角度，0 rad 也可以是有效位置。 */
    if ((config == NULL) || !isfinite(BALL_OPEN_RAD) || !isfinite(BALL_GRIP_RAD))
    {
        return false;
    }
    if ((BALL_OPEN_RAD == BALL_GRIP_RAD) ||
        (fabsf(BALL_OPEN_RAD) > config->p_max) || (fabsf(BALL_GRIP_RAD) > config->p_max))
    {
        return false;
    }

    DM_Motor_msg feedback;
    const Ground_Grip_State_e fault = close ? GROUND_GRIP_CLOSE_FAULT : GROUND_GRIP_OPEN_FAULT;
    if (ground_ready() && ground_check_feedback(&feedback, fault, BALL_TRIP_NM, BALL_TRIP_CONFIRM_MS))
    {
        const float target = close ? BALL_GRIP_RAD : BALL_OPEN_RAD;
        const float speed  = close ? BALL_CLOSE_SPEED_RAD_S : GROUND_MAX_SPEED;
        ground_move(&feedback, target, speed, speed, BALL_CMD_LIMIT_NM, !close);
    }
    return true;
}

void ground_grip(float speed)
{
    ground_grip_to(speed, (GROUND_DIR > 0) ? GROUND_MAX : GROUND_MIN);
}

void ground_grip_to(float speed, float angle_rad)
{
    if (!isfinite(speed) || (speed == 0.0f))
    {
        ground_on                = false;
        ground_grip_state        = GROUND_GRIP_IDLE;
        ground_over_torque_fault = GROUND_GRIP_IDLE;
        ground_grip_can_status   = DM_Stop(GROUND_CAN, DM_Mode_MIT, GROUND_ID);
        return;
    }

    if (speed < 0.0f)
    {
        ground_release();
        return;
    }

    DM_Motor_msg feedback;
    if (!ground_ready() ||
        !ground_check_feedback(&feedback, GROUND_GRIP_CLOSE_FAULT, GROUND_TRIP_NM, GROUND_TRIP_CONFIRM_MS))
    {
        return;
    }

    if (!isfinite(angle_rad))
    {
        ground_neutral();
        return;
    }

    const float target = fmaxf(GROUND_MIN, fminf(angle_rad, GROUND_MAX));
    ground_move(&feedback, target, speed, GROUND_MAX_SPEED, GROUND_CMD_LIMIT_NM, false);
}

/* ---------------- 天空机械臂总初始化 ---------------- */
void sky_init(void)
{
    sky_grip_init();
    /* 方向留空时按 0 处理，跳过翻转电机。 */
    (void)sky_flip_init(SKY_ARM_M3508_ID, (SKY_ARM_M3508_DIR + 0));
    sky_dm_init();
}

BSP_CAN_Status_e sky_stop(void)
{
    sky_grip(0.0f);
    if (flip_motor != NULL)
    {
        sky_flip_zero_output();
    }

    /* 再次进入天空时从新反馈开始保持，避免沿用切换前的轨迹。 */
    dm_ref_rad   = NAN;
    dm_pos_ready = false;
    if (dm_id == 0U)
    {
        return BSP_CAN_OK;
    }
    return CAN_Motor_DM_MIT(dm_bus, dm_id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}
