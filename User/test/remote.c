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

#define SKY_GRIP_SPEED_RAD_S    (-SKY_HOME_RPM * 6.28318530718f / 60.0f)
#define CH10_MIN                (-820)  // S2 原始值 172，已扣除中值 992
#define CH10_MAX                819     // S2 原始值 1811，已扣除中值 992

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

Remote_Chassis_t remote_chassis;
static DJI_Motor_t *wheels[4];                   // 左前、右前、右后、左后
static Remote_Mode_e remote_mode;
static Remote_Test_e remote_test;

static bool switches_ready;
static bool ch5_pressed;
static bool ch8_pressed;
static uint32_t pending_flips;
static bool first_lift_requested;
static bool ch9_pressed;

static Sky_Turn_e sky_turn;
static Sky_Turn_e pending_sky_turn;
static Claw_State_e sky_claw;
static Claw_State_e ground_claw;
static Claw_State_e ball_claw;
static bool sky_started;
static bool sky_suction_on;

/*---------------------------------------------------------------遥控初始化---------------------------------------------------------------*/
static void wheels_init(void)
{
    static DJI_Motor_t *const motors[] =
    {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    const uint8_t ids[] = {REMOTE_LF_ID, REMOTE_RF_ID, REMOTE_RB_ID, REMOTE_LB_ID};

    for (uint8_t index = 0U; index < 4U; index++)
    {
        const uint8_t id = ids[index];
        wheels[index] = NULL;
        if ((id < 1U) || (id > 8U))
        {
            continue;
        }

        DJI_Motor_t *motor = motors[id - 1U];
        motor->target_speed = 0;
        PID_Init(motor->speed_pid, PID_SPEED, 10.0f, 0.0f, 0.5f, M3508_OUTPUT_MAX, 0.0f);
        wheels[index] = motor;
    }
}

static void remote_control_init(Remote_Test_e test)
{
    remote_test = test;
    remote_mode = REMOTE_WAIT_MODE;
    switches_ready = false;
    ch5_pressed = false;
    ch8_pressed = false;
    pending_flips = 0U;
    first_lift_requested = false;
    ch9_pressed = false;

    remote_chassis = (Remote_Chassis_t){0};
    if (remote_test == REMOTE_FULL)
    {
        wheels_init();
    }

    sky_turn = SKY_TURN_IDLE;
    pending_sky_turn = SKY_TURN_IDLE;
    sky_claw = CLAW_IDLE;
    sky_started = false;
    sky_suction_on = false;
    ground_claw = CLAW_IDLE;
    ball_claw = CLAW_IDLE;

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

/*---------------------------------------------------------------底盘遥控---------------------------------------------------------------*/
static void remote_chassis_run(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    int16_t ch2 = Elrs.ch[1];
    int16_t ch3 = Elrs.ch[2];
    int16_t ch4 = Elrs.ch[3];
    __set_PRIMASK(mask);

    if (ch3 != 0)
    {
        remote_chassis.vy = (int16_t)(ch3 * REMOTE_FORWARD_SCALE);
    }
    else
    {
        int16_t forward = (int16_t)(ch2 * REMOTE_FORWARD_ONLY_SCALE);
        remote_chassis.vy = (forward > 0) ? forward : 0;
    }
    remote_chassis.vx = (int16_t)(ch4 * REMOTE_SIDE_SCALE);
    remote_chassis.vw = 0;

    Wheel_Control(remote_chassis.vx, remote_chassis.vy, remote_chassis.vw,
                  &remote_chassis.lf_speed, &remote_chassis.rf_speed,
                  &remote_chassis.rb_speed, &remote_chassis.lb_speed);

    const int16_t speeds[] =
    {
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
        sky_claw = toggle_claw(sky_claw);
        if (sky_claw == CLAW_RELEASE)
        {
            sky_grip_init();
        }
    }

    if (sky_claw == CLAW_GRIP)
    {
        sky_grip(SKY_GRIP_SPEED_RAD_S);
    }
    else if (sky_claw == CLAW_RELEASE)
    {
        (void)sky_grip_confirm_zero();
    }
}

static void sky_mode(bool ch8_rise, bool ch9_rise)
{
    sky_claw_run(ch9_rise);

    sky_flip_run(ch8_rise);

    if (sky_turn == SKY_TURN_FORWARD)
    {
        dm_trun();
    }
    else if (sky_turn == SKY_TURN_BACK)
    {
        dm_turnback();
    }
    else
    {
        sky_dm_hold_position();
    }

    if (sky_suction_on)
    {
        (void)bsp_sky_suction_grip();
    }
    else
    {
        (void)bsp_sky_suction_release();
    }
}

/* ---------------- 抬升 ---------------- */
static bool first_lift_interlocked(Remote_Mode_e mode, int16_t ch7)
{
    const Claw_State_e claw = (mode == REMOTE_BALL_MODE) ? ball_claw : ground_claw;
    return (ch7 == 1) && ((claw != CLAW_GRIP) || !ground_grip_holding());
}

static void remote_first_lift(Remote_Mode_e mode, int16_t ch7)
{
    first_lift_requested = true;
    if (first_lift_interlocked(mode, ch7))
    {
        first_lift(LIFT1_MID_RAD);
        return;
    }

    /* 接收层将 CH7 的负、中、正分别解析为 1、2、3 档。 */
    switch (ch7)
    {
        case 1:
            first_lift(LIFT1_LOW_RAD);
            break;
        case 2:
            first_lift(LIFT1_MID_RAD);
            break;
        case 3:
            first_lift(LIFT1_HIGH_RAD);
            break;
    }
}

static void remote_second_lift(int16_t ch10)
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
    const int32_t span = (ch10 < 0) ? -CH10_MIN : CH10_MAX;
    const int64_t travel = (int64_t)LIFT2_LEVEL_3_ECD * (ch10 + span);
    const int32_t target_ecd = (int32_t)((travel + span) / (2 * span));

    /* 1 档回零，3 档接口按实际编码值定位。 */
    const Lift2_Level_e level = (target_ecd == 0) ? LIFT2_LEVEL_1 : LIFT2_LEVEL_3;
    (void)second_lift_run(level, target_ecd);
}

static void ground_mode(bool ch9_rise)
{
    if (ch9_rise)
    {
        ground_claw = toggle_claw(ground_claw);
    }

    if (ground_claw == CLAW_GRIP)
    {
        ground_grip(REMOTE_GROUND_GRIP_SPEED);
    }
    else if (ground_claw == CLAW_RELEASE)
    {
        ground_release();
    }
    else
    {
        ground_dm_standby();
    }
}

/* ---------------- 球模式 ---------------- */
static void ball_mode(bool ch5, bool ch9_rise)
{
    if (ch5)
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

/* ---------------- CH6 模式切换 ---------------- */
static Remote_Mode_e select_mode(int16_t ch6)
{
    if (remote_test == REMOTE_SKY_ONLY)
    {
        return REMOTE_SKY_MODE;
    }

    switch (ch6)
    {
        case 1:
            return REMOTE_GROUND_MODE;
        case 2:
            return REMOTE_BALL_MODE;
        case 3:
            return REMOTE_SKY_MODE;
        default:
            return REMOTE_WAIT_MODE;
    }
}

/* 切档时共用夹爪先清零，抬升由各模式维持位置。 */
static bool pause_shared_claw(void)
{
    if ((remote_mode == REMOTE_GROUND_MODE) ||
        ((remote_mode == REMOTE_BALL_MODE) && (ball_claw != CLAW_IDLE)))
    {
        if (ground_dm_pause() != BSP_CAN_OK)
        {
            return false;
        }
    }
    ground_claw = CLAW_IDLE;
    ball_claw = CLAW_IDLE;
    return true;
}

static void remote_mode_run(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool has_frame = RC_HasFrame();
    const bool ch5 = (Elrs.A == 1);
    const int16_t ch6 = Elrs.E;
    const int16_t ch7 = Elrs.F;
    const bool ch8 = (Elrs.B == 1);
    const bool ch9 = (Elrs.C == 3);
    const int16_t ch10 = Elrs.S2;                // 接收层已扣除中值
    __set_PRIMASK(mask);

    const Remote_Mode_e next = select_mode(ch6);
    if (!has_frame || (next == REMOTE_WAIT_MODE))
    {
        sky_dm_standby();
        if (remote_test != REMOTE_SKY_ONLY)
        {
            ground_dm_standby();
            first_lift_standby();
        }
        switches_ready = false;
        pending_flips = 0U;
        pending_sky_turn = SKY_TURN_IDLE;
        return;
    }

    /* 先记录天空旋转与翻转的边沿，切档交接占用周期时也保留请求。 */
    if (next == REMOTE_SKY_MODE)
    {
        if (switches_ready && ch5 && !ch5_pressed)
        {
            const Sky_Turn_e turn = (pending_sky_turn == SKY_TURN_IDLE) ? sky_turn : pending_sky_turn;
            pending_sky_turn = (turn == SKY_TURN_FORWARD) ? SKY_TURN_BACK : SKY_TURN_FORWARD;
        }
        if (switches_ready && ch8 && !ch8_pressed)
        {
            pending_flips++;
        }
    }
    else
    {
        pending_sky_turn = SKY_TURN_IDLE;
    }
    ch5_pressed = ch5;
    ch8_pressed = ch8;

    /* 停机失败就留在原模式，下一周期重试。 */
    if ((next != remote_mode) &&
        ((remote_mode == REMOTE_GROUND_MODE) || (remote_mode == REMOTE_BALL_MODE)))
    {
        if (next == REMOTE_SKY_MODE)
        {
            second_lift_hold();
        }
        else
        {
            remote_second_lift(ch10);
        }
        const bool stopped = pause_shared_claw();
        if (next != REMOTE_SKY_MODE)
        {
            ch9_pressed = ch9;
        }
        if ((next == REMOTE_SKY_MODE) && first_lift_requested)
        {
            first_lift_hold();
        }
        else if ((next != REMOTE_SKY_MODE) && (stopped || first_lift_interlocked(next, ch7)))
        {
            /* 夹爪交接等待期间也拦截回零请求。 */
            remote_first_lift(next, ch7);
        }
        if (!stopped)
        {
            return;
        }
        remote_mode = next;
        /* 同周期只交接旧机构，避免挤占新机构的 CAN 发送邮箱。 */
        return;
    }

    /* 共用夹爪切档时记录 CH9 当前档位，进入模式后重新拨入才动作。 */
    const bool flip = (next == REMOTE_SKY_MODE) && (pending_flips != 0U);
    if (flip)
    {
        pending_flips--;
    }
    const bool ch9_rise = switches_ready && ch9 && !ch9_pressed &&
                          ((next == remote_mode) || (next == REMOTE_SKY_MODE));
    ch9_pressed = ch9;
    switches_ready = true;

    remote_mode = next;
    if (remote_mode == REMOTE_SKY_MODE)
    {
        sky_started = true;
        sky_suction_on = (ch7 == 3);
        if (pending_sky_turn != SKY_TURN_IDLE)
        {
            sky_turn = pending_sky_turn;
            pending_sky_turn = SKY_TURN_IDLE;
        }
    }
    else if (remote_mode == REMOTE_GROUND_MODE)
    {
        ground_mode(ch9_rise);
    }
    else if (remote_mode == REMOTE_BALL_MODE)
    {
        ball_mode(ch5, ch9_rise);
    }
    if (remote_test != REMOTE_SKY_ONLY)
    {
        if (remote_mode == REMOTE_SKY_MODE)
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
        else
        {
            remote_first_lift(remote_mode, ch7);
        }
    }
    /* CH6 选择输入归属。已经启动的天空机构继续执行原动作和保持。 */
    if (sky_started)
    {
        sky_mode(flip, (next == REMOTE_SKY_MODE) && ch9_rise);
    }
    else
    {
        sky_dm_standby();
    }
    if ((remote_mode == REMOTE_GROUND_MODE) || (remote_mode == REMOTE_BALL_MODE))
    {
        remote_second_lift(ch10);
    }
    else if (remote_test != REMOTE_SKY_ONLY)
    {
        second_lift_hold();
        ground_dm_standby();
    }
}

/*---------------------------------------------------------------遥控周期处理---------------------------------------------------------------*/
void remote_run(void)
{
    RC_Receive();                              // 串口出错后重新挂载 DMA
    if (remote_test == REMOTE_FULL)
    {
        remote_chassis_run();
    }
    remote_mode_run();
}
