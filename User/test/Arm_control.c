#include "Arm_control.h"

#include <math.h>
#include <string.h>

#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "main.h"

static void sky_dji_send(BSP_CAN_Bus_e bus, DJI_Motor_t *motor, DJI_Control_Mode_e mode)
{
    if (bus == BSP_CAN_BUS_1)
    {
        CAN1_Send_DJI_Motor(motor, mode);
    }
    else if (bus == BSP_CAN_BUS_2)
    {
        CAN2_Send_DJI_Motor(motor, mode);
    }
    else if (bus == BSP_CAN_BUS_3)
    {
        CAN3_Send_DJI_Motor(motor, mode);
    }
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

static DJI_Motor_t *sky_motor;
static Claw_Phase_e claw_phase;
static uint32_t claw_rx_count;
static int32_t claw_zero_ecd;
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
    static DJI_Motor_t *const motors[] =
    {
        &motor_2006.ID1, &motor_2006.ID2, &motor_2006.ID3, &motor_2006.ID4,
        &motor_2006.ID5, &motor_2006.ID6, &motor_2006.ID7, &motor_2006.ID8
    };
    const uint32_t id = SKY_ID;

    if ((id < 1U) || (id > 8U))
    {
        return;
    }

    sky_motor = motors[id - 1U];
    claw_phase = CLAW_NEED_ZERO;
    sky_grip_state = SKY_GRIP_IDLE;
    claw_pid_init();
    sky_motor->target_speed = 0;
    sky_dji_send(SKY_CAN, sky_motor, ZERO_OUTPUT);
}

/* 在临界区读取同一帧的位置和电流。 */
static Claw_Feedback_t claw_read_feedback(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Claw_Feedback_t feedback = {
        .ecd = sky_motor->total_ecd,
        .current = sky_motor->current,
        .count = sky_motor->feedback_count
    };
    __set_PRIMASK(mask);
    return feedback;
}

static bool claw_current_confirmed(bool over_current, uint32_t confirm_ms)
{
    if (!over_current)
    {
        claw_over_current = false;
        return false;
    }

    uint32_t now = BSP_GetTickMs();
    if (!claw_over_current)
    {
        claw_over_current = true;
        claw_over_since_ms = now;
    }
    return (now - claw_over_since_ms) >= confirm_ms;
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
        claw_phase = CLAW_CLOSING;
        claw_over_current = false;
        claw_pid_init();
    }

    if ((claw_phase == CLAW_CLOSING) || (claw_phase == CLAW_GRIPPED))
    {
        Claw_Feedback_t feedback = claw_read_feedback();
        if (feedback.count != claw_rx_count)
        {
            claw_rx_count = feedback.count;
            const int64_t travel = (int64_t)claw_zero_ecd - feedback.ecd;
            const int16_t current = feedback.current;
            const bool over_current = (current > SKY_HOME_CURRENT_MA) || (current < -SKY_HOME_CURRENT_MA);
            if (travel >= SKY_HOME_MAX_TRAVEL_ECD)
            {
                claw_phase = CLAW_TRAVEL_LIMIT;
            }
            else if ((claw_phase == CLAW_CLOSING) &&
                     claw_current_confirmed((travel >= 0) && over_current, SKY_HOME_CONFIRM_MS))
            {
                claw_phase = CLAW_GRIPPED;
                /* 保留速度环积分，只降低夹紧电流上限。 */
                sky_motor->speed_pid->max_out = SKY_HOLD_LIMIT_MA;
                sky_motor->speed_pid->max_iout = SKY_HOLD_LIMIT_MA;
            }
        }
        else
        {
            /* 反馈中断只清除计时，继续发送夹取指令。 */
            claw_over_current = false;
        }
    }

    if (claw_phase == CLAW_TRAVEL_LIMIT)
    {
        sky_grip_state = SKY_GRIP_HOME_FAULT;
        sky_motor->target_speed = 0;
        sky_dji_send(SKY_CAN, sky_motor, ZERO_OUTPUT);
        return false;
    }

    const bool gripped = (claw_phase == CLAW_GRIPPED);
    sky_grip_state = gripped ? SKY_GRIP_HOLDING : SKY_GRIP_HOMING;
    sky_motor->target_speed = (int16_t)(rpm * SKY_RATIO);
    sky_dji_send(SKY_CAN, sky_motor, SPEED_CONTROL);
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
        claw_rx_count = claw_read_feedback().count;
        claw_phase = CLAW_ZEROING;
        claw_over_current = false;
    }
    else if (claw_phase == CLAW_ZEROING)
    {
        Claw_Feedback_t feedback = claw_read_feedback();
        if (feedback.count != claw_rx_count)
        {
            claw_rx_count = feedback.count;
            if (claw_current_confirmed(feedback.current > SKY_ZERO_CURRENT_MA, SKY_ZERO_CONFIRM_MS))
            {
                claw_zero_ecd = feedback.ecd;
                claw_phase = CLAW_IDLE;
                sky_grip_state = SKY_GRIP_HOME_HOLD;
                sky_motor->target_speed = 0;
                sky_dji_send(SKY_CAN, sky_motor, ZERO_OUTPUT);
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

    sky_grip_state = SKY_GRIP_OPENING;
    sky_motor->target_speed = (int16_t)(SKY_ZERO_RPM * SKY_RATIO);
    sky_dji_send(SKY_CAN, sky_motor, SPEED_CONTROL);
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
        sky_dji_send(SKY_CAN, sky_motor, ZERO_OUTPUT);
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
        sky_grip_state = SKY_GRIP_IDLE;
        sky_motor->target_speed = 0;
        sky_dji_send(SKY_CAN, sky_motor, ZERO_OUTPUT);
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
#define SKY_ARM_DM_INIT_RAD     3.1741f         // 达妙输出轴初始角度，rad
#define SKY_ARM_DM_TARGET_RAD   1.618f          // 达妙输出轴转出目标位置，rad

static BSP_CAN_Bus_e dm_bus;
static uint32_t dm_id;
static float dm_speed_limit = SKY_ARM_DM_MAX_RAD_S;
static float dm_pos_sample = NAN;
static float dm_hold_rad = NAN;
static bool dm_hold_forward;
static bool dm_pos_ready;

void sky_dm_bind_enabled(BSP_CAN_Bus_e bus, uint32_t id)
{
    dm_bus = bus;
    dm_id = id;
    dm_pos_sample = NAN;
    dm_hold_rad = NAN;
    dm_pos_ready = (id != 0U);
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

static void dm_init(void)
{
    sky_dm_bind_enabled(SKY_ARM_DM_CAN, 0U);
    if (SKY_ARM_DM_ID == 0U)
    {
        return;
    }

    if (DM_Set_Mode(SKY_ARM_DM_CAN, SKY_ARM_DM_ID, DM_Mode_Pos_Speed) != BSP_CAN_OK)
    {
        return;
    }
    BSP_DelayMs(5U);

    if (DM_Stop(SKY_ARM_DM_CAN, DM_Mode_Pos_Speed, SKY_ARM_DM_ID) != BSP_CAN_OK)
    {
        return;
    }
    BSP_DelayMs(5U);

    if (sky_dm_write_overcurrent(SKY_ARM_DM_CAN, SKY_ARM_DM_ID) != BSP_CAN_OK)
    {
        return;
    }
    BSP_DelayMs(5U);

    CAN_Motor_DM_Pos_Speed(SKY_ARM_DM_CAN, SKY_ARM_DM_ID, SKY_ARM_DM_INIT_RAD, sky_dm_get_speed_limit());
    BSP_DelayMs(5U);
    if (DM_Start(SKY_ARM_DM_CAN, DM_Mode_Pos_Speed, SKY_ARM_DM_ID) == BSP_CAN_OK)
    {
        dm_id = SKY_ARM_DM_ID;
        BSP_DelayMs(5U);
        dm_turnback();
    }
}

static float dm_read_pos(void)
{
    const float pos = dm_pos_sample;
    dm_pos_sample = NAN;
    if (isfinite(pos))
    {
        return pos;
    }

    DM_Motor_msg feedback;
    if (DM_Motor_Get_Feedback(dm_bus, dm_id, &feedback))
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

    dm_pos_ready = isfinite(dm_read_pos());
    return dm_pos_ready;
}

float sky_dm_target_rad(bool forward)
{
    return forward ? SKY_ARM_DM_TARGET_RAD : SKY_ARM_DM_INIT_RAD;
}

static void dm_turn(bool forward)
{
    if (dm_id == 0U)
    {
        return;
    }

    const float pos = dm_read_pos();
    const bool has_pos = isfinite(pos);
    dm_pos_ready = dm_pos_ready || has_pos;
    const bool turn_out = dm_pos_ready && forward;
    float target = sky_dm_target_rad(turn_out);
    if (has_pos && (fabsf(pos - target) <= SKY_ARM_DM_DEADBAND_RAD))
    {
        if (!isfinite(dm_hold_rad) || (dm_hold_forward != turn_out))
        {
            /* 进入死区时只记一次位置，避免目标跟着反馈漂移。 */
            dm_hold_rad = pos;
            dm_hold_forward = turn_out;
        }
        target = dm_hold_rad;
    }
    else
    {
        dm_hold_rad = NAN;
    }
    CAN_Motor_DM_Pos_Speed(dm_bus, dm_id, target, sky_dm_get_speed_limit());
}

void dm_trun(void)
{
    dm_turn(true);
}

void dm_turnback(void)
{
    dm_turn(false);
}

/* ---------------- 天空 M3508 翻转 ---------------- */
#define SKY_ARM_M3508_MAX_RPM   10.0f           // 翻转调试的输出轴速度上限，rpm

static DJI_Motor_t *flip_motor;
static bool flip_target_set;
static int flip_dir;

bool sky_flip_init(uint32_t id, int direction)
{
    static DJI_Motor_t *const flip_motors[] =
    {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    flip_motor = NULL;
    flip_target_set = false;
    if ((id < 1U) || (id > 8U) || (id == SKY_ID) ||
        ((direction != -1) && (direction != 1)))
    {
        return false;
    }
    flip_motor = flip_motors[id - 1U];
    flip_dir = direction;
    PID_Init(flip_motor->speed_pid, PID_SPEED,
             10.0f, 0.0f, 0.5f, SKY_ARM_M3508_LIMIT_RAW, 0.0f);
    PID_Init(flip_motor->angle_pid, PID_POSITION,
             0.2f, 0.0f, 0.0f, SKY_ARM_M3508_MAX_RPM * SKY_ARM_M3508_RATIO, 0.0f);
    return true;
}

void m3508_turn(void)
{
    if (flip_motor == NULL)
    {
        return;
    }

    if (!flip_target_set)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        bool received = flip_motor->first_receive != 0U;
        int32_t ecd = flip_motor->total_ecd;
        __set_PRIMASK(mask);
        if (!received)
        {
            /* 先以零输出建立反馈映射，收到反馈后再建立翻转目标。 */
            sky_dji_send(SKY_ARM_M3508_CAN, flip_motor, ZERO_OUTPUT);
            return;
        }

        /* 输出轴转 90°，按减速比换算为转子编码值。 */
        int32_t turn_ecd = (int32_t)((8192.0f / 4.0f) * SKY_ARM_M3508_RATIO + 0.5f);
        int64_t target = (int64_t)ecd + turn_ecd * flip_dir;
        if ((target < INT32_MIN) || (target > INT32_MAX))
        {
            return;
        }
        flip_motor->target_ecd = (int32_t)target;
        flip_target_set = true;
    }

    sky_dji_send(SKY_ARM_M3508_CAN, flip_motor, ANGLE_CONTROL);
}

/* ---------------- 大地 DM4340 夹爪 ---------------- */
static bool ground_on;
static bool ground_position_mode;             // 到达夹取区后，持续发送位置目标
static bool ground_hold;

Ground_Grip_State_e ground_grip_state;
BSP_CAN_Status_e ground_grip_can_status;

BSP_CAN_Status_e ground_init(void)
{
    ground_on = false;
    ground_position_mode = false;
    ground_hold = false;
    ground_grip_state = GROUND_GRIP_IDLE;

    ground_grip_can_status = DM_Stop(GROUND_CAN, DM_Mode_MIT, GROUND_ID);
    if (ground_grip_can_status != BSP_CAN_OK)
    {
        return ground_grip_can_status;
    }
    BSP_DelayMs(5U);

    ground_grip_can_status = DM_Set_Mode(GROUND_CAN, GROUND_ID, DM_Mode_MIT);
    if (ground_grip_can_status != BSP_CAN_OK)
    {
        return ground_grip_can_status;
    }
    BSP_DelayMs(5U);

    ground_grip_can_status = CAN_Motor_DM_MIT(GROUND_CAN, GROUND_ID, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    if (ground_grip_can_status != BSP_CAN_OK)
    {
        return ground_grip_can_status;
    }
    BSP_DelayMs(5U);

    ground_grip_can_status = DM_Start(GROUND_CAN, DM_Mode_MIT, GROUND_ID);
    ground_on = (ground_grip_can_status == BSP_CAN_OK);
    return ground_grip_can_status;
}

bool grip_torque_check(float torque, float limit)
{
    return (limit > 0.0f) && (fabsf(torque) > limit);
}

/* 停止后先重新使能，下一周期再发送动作目标。 */
static bool ground_ready(void)
{
    if (ground_on)
    {
        return true;
    }

    ground_grip_state = GROUND_GRIP_STARTING;
    ground_grip_can_status = DM_Start(GROUND_CAN, DM_Mode_MIT, GROUND_ID);
    ground_on = (ground_grip_can_status == BSP_CAN_OK);
    return false;
}

void ground_release(void)
{
    ground_position_mode = false;
    ground_hold = false;
    if (!ground_ready())
    {
        return;
    }

    ground_grip_state = GROUND_GRIP_OPENING;
    ground_grip_can_status = CAN_Motor_DM_MIT(GROUND_CAN, GROUND_ID, GROUND_ZERO, 0.0f,
                                            GROUND_KP, GROUND_KD, 0.0f);
}

void ground_grip(float speed)
{
    ground_grip_to(speed, GROUND_B);
}

void ground_grip_to(float speed, float angle_rad)
{
    if (speed == 0.0f)
    {
        ground_on = false;
        ground_position_mode = false;
        ground_hold = false;
        ground_grip_state = GROUND_GRIP_IDLE;
        ground_grip_can_status = DM_Stop(GROUND_CAN, DM_Mode_MIT, GROUND_ID);
        return;
    }

    if (speed < 0.0f)
    {
        ground_release();
        return;
    }

    if (!ground_ready())
    {
        return;
    }

    DM_Motor_msg feedback;
    if (!DM_Motor_Get_Feedback(GROUND_CAN, GROUND_ID, &feedback))
    {
        return;
    }

    float pos = feedback.position_rad;
    float entry = (GROUND_DIR > 0) ? GROUND_MIN : GROUND_MAX;
    if (pos * GROUND_DIR >= entry * GROUND_DIR)
    {
        ground_position_mode = true;
    }
    if (!ground_hold && (pos >= GROUND_MIN) && (pos <= GROUND_MAX))
    {
        ground_hold = grip_torque_check(feedback.torque_nm, GROUND_TORQUE);
    }

    float angle = 0.0f;
    float vel = fminf(speed, GROUND_MAX_SPEED) * GROUND_DIR;
    float kp = 0.0f;
    ground_grip_state = GROUND_GRIP_APPROACH;
    if (ground_position_mode)
    {
        angle = ground_hold ? GROUND_A : angle_rad;
        vel = 0.0f;
        kp = GROUND_KP;
        ground_grip_state = ground_hold ? GROUND_GRIP_HOLDING : GROUND_GRIP_POSITION_B;
    }

    ground_grip_can_status = CAN_Motor_DM_MIT(GROUND_CAN, GROUND_ID, angle, vel,
                                            kp, GROUND_KD, 0.0f);
}

/* ---------------- 天空机械臂总初始化 ---------------- */
void sky_init(void)
{
    sky_grip_init();
    /* 方向留空时按 0 处理，跳过翻转电机。 */
    (void)sky_flip_init(SKY_ARM_M3508_ID, (SKY_ARM_M3508_DIR + 0));
    dm_init();
}
