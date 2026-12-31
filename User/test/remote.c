#include "remote.h"

#include <stdbool.h>
#include <stddef.h>

#include "Arm_control.h"
#include "bsp_suction.h"
#include "chassis_control.h"
#include "dji_motor.h"
#include "lift.h"
#include "main.h"
#include "remote_revice.h"

#define SKY_GRIP_SPEED_RAD_S (-SKY_HOME_RPM * 6.28318530718f / 60.0f)
#define CH10_MIN             (-820)  // S2 原始值 172，已扣除中值 992
#define CH10_MAX             819     // S2 原始值 1811，已扣除中值 992
#define GROUND_FOLD_RAD      0.0f    // 收回时的夹爪角度，rad
#define GROUND_FOLD_TOL_RAD  0.05f   // 夹爪到位误差，rad
#define GROUND_LIFT_TOL_RAD  0.2f    // 一级抬升到位误差，rad

/* 启动时选定测试范围，CH6 只切换上层机构的动作。 */
typedef enum
{
    REMOTE_FULL,
    REMOTE_ARM_ONLY,
    REMOTE_SKY_ONLY
} Remote_Test_e;

typedef enum
{
    SKY_TURN_IDLE = 0,
    SKY_TURN_BACK,
    SKY_TURN_FORWARD
} Sky_Turn_e;

typedef enum
{
    CLAW_IDLE = 0,
    CLAW_GRIP,
    CLAW_RELEASE
} Claw_State_e;

typedef enum
{
    GROUND_DEPLOY_IDLE = 0,
    GROUND_DEPLOY_RAISING,
    GROUND_DEPLOY_OPEN,
    GROUND_DEPLOY_FOLDING,
    GROUND_DEPLOY_LOWERING
} Ground_Deploy_State_e;

typedef struct
{
    bool has_frame;
    bool ch5;
    int16_t ch6;
    int16_t ch7;
    bool ch8;
    bool ch9;
    int16_t ch10;
} Remote_Arm_Input_t;

typedef struct
{
    bool ready;
    bool ch5_pressed;
    bool ch8_pressed;
    bool ch9_pressed;
} Remote_Switches_t;

typedef struct
{
    Sky_Turn_e turn;
    Claw_State_e claw;
    bool started;
    bool suction_on;

    /* 切档交接期间允许记录请求，接管后再执行。 */
    Sky_Turn_e pending_turn;
    bool pending_suction_on;
    int16_t previous_ch7;
    int32_t pending_flip_steps;
} Remote_Sky_t;

Remote_Chassis_t remote_chassis;
static DJI_Motor_t *wheels[4];  // 左前、右前、右后、左后
static Remote_Mode_e remote_mode;
static Remote_Test_e remote_test;
static Remote_Switches_t switches;
static Remote_Sky_t sky;
static Claw_State_e ball_claw;
static Ground_Deploy_State_e ground_deploy;
static bool first_lift_requested;

/* ---------------- 初始化 ---------------- */
static void wheels_init(void)
{
    static DJI_Motor_t *const motors[] = {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    const uint8_t ids[] = { REMOTE_LF_ID, REMOTE_RF_ID, REMOTE_RB_ID, REMOTE_LB_ID };

    for (uint8_t index = 0U; index < 4U; index++)
    {
        const uint8_t id = ids[index];
        wheels[index]    = NULL;
        if ((id < 1U) || (id > 8U))
        {
            continue;
        }

        DJI_Motor_t *motor  = motors[id - 1U];
        motor->target_speed = 0;
        PID_Init(motor->speed_pid, PID_SPEED, 10.0f, 0.0f, 0.5f, M3508_OUTPUT_MAX, 0.0f);
        wheels[index] = motor;
    }
}

static void remote_control_init(Remote_Test_e test)
{
    remote_test          = test;
    remote_mode          = REMOTE_WAIT_MODE;
    switches             = (Remote_Switches_t){ 0 };
    sky                  = (Remote_Sky_t){ 0 };
    first_lift_requested = false;
    ball_claw            = CLAW_IDLE;
    ground_deploy        = GROUND_DEPLOY_IDLE;
    arm_box_reset();

    remote_chassis = (Remote_Chassis_t){ 0 };
    if (remote_test == REMOTE_FULL)
    {
        wheels_init();
    }

    /* 上电先启动三台达妙，发送失败由对应的周期函数续发配置。 */
    sky_init();
    if (remote_test != REMOTE_SKY_ONLY)
    {
        (void)ground_init();
        (void)lift_init();
    }

    RC_Receive();
}

void remote_init(void)
{
    remote_control_init(REMOTE_FULL);
}

void remote_arm_init(void)
{
    remote_control_init(REMOTE_ARM_ONLY);
}

void remote_sky_only_init(void)
{
    remote_control_init(REMOTE_SKY_ONLY);
}

/* ---------------- 底盘遥控 ---------------- */
static void remote_chassis_run(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    int16_t ch2 = Elrs.right_y;
    int16_t ch3 = Elrs.left_y;
    int16_t ch4 = Elrs.left_x;
    __set_PRIMASK(mask);

    if (ch3 != 0)
    {
        remote_chassis.vy = (int16_t)(ch3 * REMOTE_FORWARD_SCALE);
    }
    else
    {
        int16_t forward   = (int16_t)(ch2 * REMOTE_FORWARD_ONLY_SCALE);
        remote_chassis.vy = (forward > 0) ? forward : 0;
    }
    remote_chassis.vx = (int16_t)(ch4 * REMOTE_SIDE_SCALE);
    remote_chassis.vw = 0;

    Wheel_Control(remote_chassis.vx, remote_chassis.vy, remote_chassis.vw,
                  &remote_chassis.lf_speed, &remote_chassis.rf_speed,
                  &remote_chassis.rb_speed, &remote_chassis.lb_speed);

    const int16_t speeds[] = {
        remote_chassis.lf_speed, remote_chassis.rf_speed,
        remote_chassis.rb_speed, remote_chassis.lb_speed
    };
    for (uint8_t index = 0U; index < 4U; index++)
    {
        DJI_Motor_t *motor = wheels[index];
        if (motor == NULL)
        {
            continue;
        }

        /* 首次零输出发送建立驱动的反馈映射，收到反馈后再给运动目标。 */
        motor->target_speed = (motor->first_receive != 0U) ? speeds[index] : 0;
        DJI_CAN_Send_Motor(REMOTE_CAN, motor, SPEED_CONTROL);
    }
}

/* CH9 每次拨入第 3 档切换一次。空闲时第一次拨入为夹取。 */
static Claw_State_e toggle_claw(Claw_State_e state)
{
    return (state == CLAW_GRIP) ? CLAW_RELEASE : CLAW_GRIP;
}

/* ---------------- 天空模式 ---------------- */
static void sky_claw_run(bool ch9_rise)
{
    if (ch9_rise)
    {
        sky.claw = toggle_claw(sky.claw);
        if (sky.claw == CLAW_RELEASE)
        {
            sky_grip_init();
        }
    }

    if (sky.claw == CLAW_GRIP)
    {
        sky_grip(SKY_GRIP_SPEED_RAD_S);
    }
    else if (sky.claw == CLAW_RELEASE)
    {
        (void)sky_grip_confirm_zero();
    }
}

static int32_t sky_apply_requests(void)
{
    sky.started    = true;
    sky.suction_on = sky.pending_suction_on;
    if (sky.pending_turn != SKY_TURN_IDLE)
    {
        sky.turn         = sky.pending_turn;
        sky.pending_turn = SKY_TURN_IDLE;
    }

    const int32_t flip_steps = sky.pending_flip_steps;
    sky.pending_flip_steps   = 0;
    return flip_steps;
}

/* 已经启动的天空机构在 CH6 切走后继续执行原动作和保持。 */
static void sky_run(int32_t flip_steps, bool ch9_rise)
{
    if (!sky.started)
    {
        sky_dm_standby();
        return;
    }

    sky_claw_run(ch9_rise);
    sky_flip_run(flip_steps);

    if (sky.turn == SKY_TURN_FORWARD)
    {
        dm_trun();
    }
    else if (sky.turn == SKY_TURN_BACK)
    {
        dm_turnback();
    }
    else
    {
        sky_dm_hold_position();
    }

    if (sky.suction_on)
    {
        (void)bsp_sky_suction_grip();
    }
    else
    {
        (void)bsp_sky_suction_release();
    }
}

static void first_lift_hold_or_standby(void)
{
    if (first_lift_requested)
    {
        first_lift_hold();
    }
    else
    {
        first_lift_standby();
    }
}

/* ---------------- 大地展开与收回 ---------------- */
static void ground_deploy_run(bool ch8_rise)
{
    if (ch8_rise)
    {
        if ((ground_deploy == GROUND_DEPLOY_IDLE) ||
            ((ground_deploy == GROUND_DEPLOY_LOWERING) &&
             first_lift_at_target(LIFT1_LOW_RAD, GROUND_LIFT_TOL_RAD)))
        {
            ground_deploy = GROUND_DEPLOY_RAISING;
        }
        else if (ground_deploy == GROUND_DEPLOY_OPEN)
        {
            /* 已进入展开高度，可从当前位置反向收爪。 */
            ground_deploy = GROUND_DEPLOY_FOLDING;
        }
    }

    if (ground_deploy == GROUND_DEPLOY_IDLE)
    {
        ground_dm_standby();
        first_lift_hold_or_standby();
        return;
    }

    first_lift_requested = true;
    if ((ground_deploy == GROUND_DEPLOY_RAISING) &&
        first_lift_at_target(LIFT1_MID_RAD, GROUND_LIFT_TOL_RAD))
    {
        ground_deploy = GROUND_DEPLOY_OPEN;
    }

    switch (ground_deploy)
    {
        case GROUND_DEPLOY_RAISING:
            ground_dm_standby();
            break;
        case GROUND_DEPLOY_OPEN:
            ground_release();
            break;
        case GROUND_DEPLOY_FOLDING:
        case GROUND_DEPLOY_LOWERING:
            ground_grip_to(GROUND_MAX_SPEED, GROUND_FOLD_RAD);
            if ((ground_grip_state != GROUND_GRIP_CLOSE_FAULT) &&
                grip_dm_at_target(GROUND_FOLD_RAD, GROUND_FOLD_TOL_RAD))
            {
                ground_deploy = GROUND_DEPLOY_LOWERING;
                first_lift(LIFT1_LOW_RAD);
                return;
            }
            if (ground_deploy == GROUND_DEPLOY_LOWERING)
            {
                first_lift_hold();
                return;
            }
            break;
        case GROUND_DEPLOY_IDLE:
            break;
    }
    first_lift(LIFT1_MID_RAD);
}

/* ---------------- 球模式 ---------------- */
static bool ball_lift_interlocked(int16_t ch7)
{
    /* 切档后夹爪位置可能仍处于夹取位置，需先给出张开指令。 */
    return (ch7 == RC_GEAR_LOW) && (ball_claw != CLAW_RELEASE);
}

static void ball_first_lift(int16_t ch7)
{
    first_lift_requested = true;
    if (ball_lift_interlocked(ch7))
    {
        first_lift(LIFT1_MID_RAD);
        return;
    }

    /* 接收层将 CH7 的负、中、正分别解析为 1、2、3 档。 */
    switch (ch7)
    {
        case RC_GEAR_LOW:
            first_lift(LIFT1_LOW_RAD);
            break;
        case RC_GEAR_MID:
            first_lift(LIFT1_MID_RAD);
            break;
        case RC_GEAR_HIGH:
            first_lift(LIFT1_HIGH_RAD);
            break;
    }
}

static void ball_second_lift(int16_t ch10)
{
    /* 两侧量程分别缩放，保留旋钮原始分辨率。中点对应一半行程。 */
    if (ch10 < CH10_MIN)
    {
        ch10 = CH10_MIN;
    }
    else if (ch10 > CH10_MAX)
    {
        ch10 = CH10_MAX;
    }
    const int32_t span       = (ch10 < 0) ? -CH10_MIN : CH10_MAX;
    const int64_t travel     = (int64_t)LIFT2_LEVEL_3_ECD * (ch10 + span);
    const int32_t target_ecd = (int32_t)((travel + span) / (2 * span));

    /* 1 档回零，3 档接口按实际编码值定位。 */
    const Lift2_Level_e level = (target_ecd == 0) ? LIFT2_LEVEL_1 : LIFT2_LEVEL_3;
    (void)second_lift_run(level, target_ecd);
}

static void ball_claw_and_suction_run(bool ch8, bool ch9_rise)
{
    if (ch8)
    {
        (void)bsp_ball_suction_grip();
    }
    else
    {
        (void)bsp_ball_suction_release();
    }

    if (ch9_rise)
    {
        ball_claw = toggle_claw(ball_claw);
    }
    if (ball_claw == CLAW_IDLE)
    {
        ground_dm_standby();
        return;
    }

    /* 开合角度未标定时，取消这次夹取或松开请求。 */
    if (!ball_grip(ball_claw == CLAW_GRIP))
    {
        ball_claw = CLAW_IDLE;
        ground_dm_standby();
    }
}

/* ---------------- 上层遥控输入 ---------------- */
static Remote_Arm_Input_t remote_read_arm_input(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const Remote_Arm_Input_t input = {
        .has_frame = RC_HasFrame(),
        .ch5       = (Elrs.A == 1),
        .ch6       = Elrs.E,
        .ch7       = Elrs.F,
        .ch8       = (Elrs.B == 1),
        .ch9       = (Elrs.C == RC_GEAR_HIGH),
        .ch10      = Elrs.S2  // 接收层已扣除中值
    };
    __set_PRIMASK(mask);
    return input;
}

static void sky_clear_requests(void)
{
    sky.pending_turn       = SKY_TURN_IDLE;
    sky.previous_ch7       = 0;
    sky.pending_flip_steps = 0;
    sky.pending_suction_on = sky.suction_on;
}

/* 切档交接期间保留天空请求，CH7 首次进入天空时只记录档位。 */
static void sky_record_requests(int16_t ch7, bool ch5_rise, bool ch8_rise)
{
    if (ch5_rise)
    {
        const Sky_Turn_e turn = (sky.pending_turn == SKY_TURN_IDLE) ? sky.turn : sky.pending_turn;
        sky.pending_turn      = (turn == SKY_TURN_FORWARD) ? SKY_TURN_BACK : SKY_TURN_FORWARD;
        if (sky.pending_turn == SKY_TURN_BACK)
        {
            sky.pending_suction_on = true;
        }
    }
    if ((sky.previous_ch7 != 0) && (ch7 != sky.previous_ch7))
    {
        if ((ch7 == RC_GEAR_HIGH) && (sky.pending_flip_steps < INT32_MAX))
        {
            sky.pending_flip_steps++;
        }
        else if ((ch7 == RC_GEAR_LOW) && (sky.pending_flip_steps > INT32_MIN))
        {
            sky.pending_flip_steps--;
        }
    }
    sky.previous_ch7 = ch7;
    if (ch8_rise)
    {
        sky.pending_suction_on = false;
    }
}

/* ---------------- CH6 模式切换 ---------------- */
static Remote_Mode_e select_mode(int16_t ch6)
{
    if (remote_test == REMOTE_SKY_ONLY)
    {
        return REMOTE_SKY_MODE;
    }

    switch (ch6)
    {
        case RC_GEAR_LOW:
            return REMOTE_GROUND_MODE;
        case RC_GEAR_MID:
            return REMOTE_BALL_MODE;
        case RC_GEAR_HIGH:
            return REMOTE_SKY_MODE;
        default:
            return REMOTE_WAIT_MODE;
    }
}

static bool mode_uses_shared_claw(Remote_Mode_e mode)
{
    return (mode == REMOTE_GROUND_MODE) || (mode == REMOTE_BALL_MODE);
}

static bool pause_shared_claw(void)
{
    const bool needs_pause = (remote_mode == REMOTE_GROUND_MODE) ||
                             ((remote_mode == REMOTE_BALL_MODE) && (ball_claw != CLAW_IDLE));
    if (needs_pause && (ground_dm_pause() != BSP_CAN_OK))
    {
        return false;
    }
    ball_claw = CLAW_IDLE;
    arm_box_reset();
    ground_deploy = GROUND_DEPLOY_IDLE;
    return true;
}

/* 本周期只交接旧机构，夹爪清零成功后提交新模式。 */
static void remote_handover(Remote_Mode_e next, const Remote_Arm_Input_t *input)
{
    if (next == REMOTE_BALL_MODE)
    {
        ball_second_lift(input->ch10);
    }
    else
    {
        second_lift_hold();
    }

    const bool stopped = pause_shared_claw();
    if (next != REMOTE_SKY_MODE)
    {
        switches.ch9_pressed = input->ch9;
    }
    if ((next != REMOTE_BALL_MODE) && first_lift_requested)
    {
        first_lift_hold();
    }
    else if ((next == REMOTE_BALL_MODE) && (stopped || ball_lift_interlocked(input->ch7)))
    {
        /* 夹爪交接等待期间也拦截回零请求。 */
        ball_first_lift(input->ch7);
    }
    if (stopped)
    {
        remote_mode = next;
    }
}

/* ---------------- 上层机构执行 ---------------- */
static void remote_wait_for_input(void)
{
    sky_dm_standby();
    if (remote_test != REMOTE_SKY_ONLY)
    {
        ground_dm_standby();
        first_lift_standby();
    }
    switches.ready = false;
    sky_clear_requests();
}

static void remote_run_outputs(const Remote_Arm_Input_t *input, bool ground_ch8_rise, bool ch9_rise)
{
    int32_t flip_steps = 0;
    switch (remote_mode)
    {
        case REMOTE_SKY_MODE:
            flip_steps = sky_apply_requests();
            if (remote_test != REMOTE_SKY_ONLY)
            {
                first_lift_hold_or_standby();
            }
            break;
        case REMOTE_GROUND_MODE:
            ground_deploy_run(ground_ch8_rise);
            break;
        case REMOTE_BALL_MODE:
            ball_claw_and_suction_run(input->ch8, ch9_rise);
            ball_first_lift(input->ch7);
            break;
        default:
            return;
    }

    sky_run(flip_steps, (remote_mode == REMOTE_SKY_MODE) && ch9_rise);

    if (remote_mode == REMOTE_BALL_MODE)
    {
        ball_second_lift(input->ch10);
    }
    else if (remote_test != REMOTE_SKY_ONLY)
    {
        second_lift_hold();
        if (remote_mode == REMOTE_SKY_MODE)
        {
            ground_dm_standby();
        }
    }
}

static void remote_mode_run(void)
{
    const Remote_Arm_Input_t input = remote_read_arm_input();
    const Remote_Mode_e next       = select_mode(input.ch6);
    if (!input.has_frame || (next == REMOTE_WAIT_MODE))
    {
        remote_wait_for_input();
        return;
    }

    const bool ch5_rise        = switches.ready && input.ch5 && !switches.ch5_pressed;
    const bool ch8_rise        = switches.ready && input.ch8 && !switches.ch8_pressed;
    const bool ground_ch8_rise = ch8_rise && (next == REMOTE_GROUND_MODE) && (remote_mode == next);
    if (next == REMOTE_SKY_MODE)
    {
        sky_record_requests(input.ch7, ch5_rise, ch8_rise);
    }
    else
    {
        sky_clear_requests();
    }
    switches.ch5_pressed = input.ch5;
    switches.ch8_pressed = input.ch8;

    if ((next != remote_mode) && mode_uses_shared_claw(remote_mode))
    {
        remote_handover(next, &input);
        return;
    }

    /* 共用夹爪切档时记录 CH9 当前档位，进入模式后重新拨入才动作。 */
    const bool ch9_rise = switches.ready && input.ch9 && !switches.ch9_pressed &&
                          ((next == remote_mode) || (next == REMOTE_SKY_MODE));
    switches.ch9_pressed = input.ch9;
    switches.ready       = true;
    remote_mode          = next;
    remote_run_outputs(&input, ground_ch8_rise, ch9_rise);
}

/* ---------------- 遥控周期处理 ---------------- */
void remote_run(void)
{
    RC_Receive();  // 串口出错后重新挂载 DMA
    if (remote_test == REMOTE_FULL)
    {
        remote_chassis_run();
    }
    remote_mode_run();
}
