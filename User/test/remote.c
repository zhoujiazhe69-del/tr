#include "remote.h"

#include "Arm_control.h"
#include "bsp_suction.h"
#include "chassis_control.h"
#include "dji_motor.h"
#include "main.h"
#include "remote_revice.h"

#define SKY_GRIP_SPEED_RAD_S    (-SKY_HOME_RPM * 6.28318530718f / 60.0f)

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
} claw_state_e;

Remote_Chassis_t remote_chassis;
static DJI_Motor_t *wheels[4];                   // 左前、右前、右后、左后
static Remote_Mode_e remote_mode;
static bool sky_only;
static Sky_Turn_e sky_turn;
static claw_state_e sky_claw;
static claw_state_e ground_claw;
static bool ch5_pressed;
static bool ch8_pressed;
static bool ch9_pressed;
static bool sky_switches_ready;
static bool sky_flip_on;
static bool ground_ready;

/*---------------------------------------------------------------遥控初始化---------------------------------------------------------------*/
static void remote_control_init(bool sky_only_mode)
{
    static DJI_Motor_t *const motors[] =
    {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    const uint8_t ids[] = {REMOTE_LF_ID, REMOTE_RF_ID, REMOTE_RB_ID, REMOTE_LB_ID};

    sky_only = sky_only_mode;
    remote_mode = sky_only ? REMOTE_SKY_MODE : REMOTE_MODE;
    remote_chassis = (Remote_Chassis_t){0};
    for (uint8_t index = 0U; index < 4U; index++)
    {
        wheels[index] = NULL;
        if (!sky_only && (ids[index] >= 1U) && (ids[index] <= 8U))
        {
            wheels[index] = motors[ids[index] - 1U];
            wheels[index]->target_speed = 0;
            /* 沿用现有 M3508 速度环初值。 */
            PID_Init(wheels[index]->speed_pid, PID_SPEED,
                     10.0f, 0.0f, 0.5f, M3508_OUTPUT_MAX, 0.0f);
        }
    }

    sky_turn = SKY_TURN_IDLE;
    sky_claw = CLAW_IDLE;
    ground_claw = CLAW_IDLE;
    ch5_pressed = false;
    ch8_pressed = false;
    ch9_pressed = false;
    sky_switches_ready = false;
    sky_flip_on = false;
    ground_ready = false;
    if (remote_mode == REMOTE_SKY_MODE)
    {
        sky_init();
    }
    else if (remote_mode == REMOTE_GROUND_MODE || remote_mode == REMOTE_BALL_MODE)
    {
        ground_ready = (ground_init() == BSP_CAN_OK);
    }

    RC_Receive();
}

void remote_init(void)
{
    remote_control_init(false);
}

void remote_sky_only_init(void)
{
    remote_control_init(true);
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
        if (REMOTE_CAN == BSP_CAN_BUS_1)
        {
            CAN1_Send_DJI_Motor(motor, SPEED_CONTROL);
        }
        else if (REMOTE_CAN == BSP_CAN_BUS_2)
        {
            CAN2_Send_DJI_Motor(motor, SPEED_CONTROL);
        }
        else if (REMOTE_CAN == BSP_CAN_BUS_3)
        {
            CAN3_Send_DJI_Motor(motor, SPEED_CONTROL);
        }
    }
}

/*---------------------------------------------------------------模式控制---------------------------------------------------------------*/
static void sky_mode(bool ch5, bool ch8, bool ch9, int16_t ch10)
{
    /* 首帧只记录开关位置，防止上电前拨到的档位触发动作。 */
    if (sky_switches_ready)
    {
        if (ch5 && !ch5_pressed)
        {
            sky_turn = (sky_turn == SKY_TURN_FORWARD) ? SKY_TURN_BACK : SKY_TURN_FORWARD;
        }
        if (ch8 && !ch8_pressed)
        {
            sky_claw = (sky_claw == CLAW_GRIP) ? CLAW_RELEASE : CLAW_GRIP;
            if (sky_claw == CLAW_RELEASE)
            {
                sky_grip_init();
            }
        }
        sky_flip_on = sky_flip_on || (ch9 && !ch9_pressed);
    }
    ch5_pressed = ch5;
    ch8_pressed = ch8;
    ch9_pressed = ch9;
    sky_switches_ready = true;

    if (sky_claw == CLAW_GRIP)
    {
        sky_grip(SKY_GRIP_SPEED_RAD_S);
    }
    else if (sky_claw == CLAW_RELEASE)
    {
        (void)sky_grip_confirm_zero();
    }

    if (sky_flip_on)
    {
        m3508_turn();
    }

    if (sky_only)
    {
        return;
    }

    if (ch10 > 0)
    {
        (void)bsp_sky_suction_grip();
    }
    else
    {
        (void)bsp_sky_suction_release();
    }
}

static void ground_mode(bool ch8, int16_t ch10)
{
    if (ch10 > 0)
    {
        (void)bsp_ground_suction_grip();
    }
    else
    {
        (void)bsp_ground_suction_release();
    }

    if (!ground_ready)
    {
        return;
    }

    if (ch8 && !ch8_pressed)
    {
        ground_claw = (ground_claw == CLAW_GRIP) ? CLAW_RELEASE : CLAW_GRIP;
    }
    ch8_pressed = ch8;

    if (ground_claw == CLAW_GRIP)
    {
        ground_grip_to(REMOTE_GROUND_GRIP_SPEED, GROUND_B);
    }
    else if (ground_claw == CLAW_RELEASE)
    {
        ground_release();
    }
}

static void ball_mode(bool ch8, int16_t ch10)
{
    if (ch10 > 0)
    {
        (void)bsp_ground_suction_grip();
    }
    else
    {
        (void)bsp_ground_suction_release();
    }

    if (!ground_ready)
    {
        return;
    }

    if (ch8 && !ch8_pressed)
    {
        ground_claw = (ground_claw == CLAW_GRIP) ? CLAW_RELEASE : CLAW_GRIP;
    }
    ch8_pressed = ch8;

    if (ground_claw == CLAW_GRIP)
    {
        ground_grip_to(REMOTE_GROUND_GRIP_SPEED, GROUND_B);
    }
    else if (ground_claw == CLAW_RELEASE)
    {
        ground_release();
    }
}

static void remote_mode_run(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool has_frame = RC_HasFrame();
    bool ch5 = (Elrs.A == 1);
    bool ch8 = (Elrs.B == 1);
    bool ch9 = (Elrs.C == 3);                    // C 拨入第 3 档启动翻转
    int16_t ch10 = Elrs.S2;                     // 接收层已扣除中值
    __set_PRIMASK(mask);

    if (!has_frame)
    {
        return;
    }

    switch (remote_mode)
    {
        case REMOTE_SKY_MODE:
            sky_mode(ch5, ch8, ch9, ch10);
            break;
        case REMOTE_GROUND_MODE:
            ground_mode(ch8, ch10);
            break;
        case REMOTE_BALL_MODE:
            ball_mode(ch8, ch10);
            break;
    }
}

/*---------------------------------------------------------------遥控周期处理---------------------------------------------------------------*/
void remote_run(void)
{
    RC_Receive();                              // 串口出错后重新挂载 DMA
    if (!sky_only)
    {
        remote_chassis_run();
    }
    remote_mode_run();

    if (remote_mode == REMOTE_SKY_MODE && sky_turn != SKY_TURN_IDLE)
    {
        if (sky_turn == SKY_TURN_FORWARD)
        {
            dm_trun();
        }
        else
        {
            dm_turnback();
        }
    }
}
