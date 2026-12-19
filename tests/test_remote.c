#include <assert.h>
#include <stdio.h>

#include "Arm_control.h"
#include "bsp_suction.h"
#include "bsp_uart.h"
#include "remote.h"
#include "remote_revice.h"
#include "dji_motor.h"

uint32_t test_irq_mask;

static BSP_UART_RxCallback uart_rx;
static unsigned int receive_starts;
static unsigned int sky_inits;
static unsigned int sky_grip_inits;
static unsigned int sky_zero_calls;
static unsigned int ground_inits;
static int dm_action;                            // 1 转出，-1 返回
static int sky_claw_action;                      // 1 夹取，-1 松开
static int ground_claw_action;
static bool flip_action;
static int suction_action;                       // 1 吸合，-1 断开
static int ground_suction_action;
static unsigned int send_calls;
static BSP_CAN_Frame_t sent_frames[3];           //0x200、0x1FF、0x2FF
static BSP_CAN_RxCallback_t callbacks[BSP_CAN_BUS_COUNT];

BSP_Status BSP_UART_StartReceive(BSP_UART_Id uart, BSP_UART_RxCallback callback)
{
    assert(uart == BSP_UART_REMOTE && callback != NULL);
    uart_rx = callback;
    receive_starts++;
    return BSP_OK;
}

void sky_init(void)
{
    sky_inits++;
}

void sky_grip_init(void)
{
    sky_grip_inits++;
}

void sky_grip(float speed)
{
    assert(speed >= 0.0f);
    sky_claw_action = (speed > 0.0f) ? 1 : 0;
}

bool sky_grip_confirm_zero(void)
{
    sky_zero_calls++;
    return true;
}

void dm_trun(void)
{
    dm_action = 1;
}

void dm_turnback(void)
{
    dm_action = -1;
}

BSP_CAN_Status_e ground_init(void)
{
    ground_inits++;
    return BSP_CAN_OK;
}

void ground_grip_to(float speed, float angle_rad)
{
    assert(speed == REMOTE_GROUND_GRIP_SPEED && angle_rad == GROUND_B);
    ground_claw_action = 1;
}

void ground_release(void)
{
    ground_claw_action = -1;
}

void m3508_turn(void)
{
    flip_action = true;
}

BSP_Status bsp_sky_suction_grip(void)
{
    suction_action = 1;
    return BSP_OK;
}

BSP_Status bsp_sky_suction_release(void)
{
    suction_action = -1;
    return BSP_OK;
}

BSP_Status bsp_ground_suction_grip(void)
{
    ground_suction_action = 1;
    return BSP_OK;
}

BSP_Status bsp_ground_suction_release(void)
{
    ground_suction_action = -1;
    return BSP_OK;
}

BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e bus, BSP_CAN_RxCallback_t callback)
{
    assert((unsigned int)bus < BSP_CAN_BUS_COUNT);
    callbacks[bus] = callback;
    return BSP_CAN_OK;
}

BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    assert(bus == REMOTE_CAN && frame != NULL && frame->length == 8U);
    assert((frame->id == 0x200U) || (frame->id == 0x1FFU) || (frame->id == 0x2FFU));
    unsigned int group = (frame->id == 0x200U) ? 0U : (frame->id == 0x1FFU ? 1U : 2U);
    sent_frames[group] = *frame;
    send_calls++;
    return BSP_CAN_OK;
}

static void Check_Wheels(int16_t lf, int16_t rf, int16_t rb, int16_t lb)
{
    assert(remote_chassis.lf_speed == lf);
    assert(remote_chassis.rf_speed == rf);
    assert(remote_chassis.rb_speed == rb);
    assert(remote_chassis.lb_speed == lb);
}

static void Run_Channels(int16_t ch1, int16_t ch2, int16_t ch3, int16_t ch4)
{
    Elrs.ch[0] = ch1;
    Elrs.ch[1] = ch2;
    Elrs.ch[2] = ch3;
    Elrs.ch[3] = ch4;
    remote_run();
    assert(test_irq_mask == 0U);
}

static void Send_Mode_Controls(uint16_t ch5, uint16_t ch8, uint16_t gear, uint16_t ch10)
{
    uint8_t frame[26] = {0xC8U, 0x18U, 0x16U};
    const uint16_t channels[] = {960U, 992U, 992U, 992U, ch5, gear, gear, ch8, gear, ch10};
    for (unsigned int channel = 0U; channel < sizeof(channels) / sizeof(channels[0]); channel++)
    {
        for (unsigned int bit = 0U; bit < 11U; bit++)
        {
            unsigned int offset = channel * 11U + bit;
            frame[3U + offset / 8U] |= ((channels[channel] >> bit) & 1U) << (offset % 8U);
        }
    }

    uart_rx(frame, sizeof(frame));
    assert(RC_HasFrame());
    assert(Elrs.A == (ch5 > 1042U) && Elrs.B == (ch8 > 1042U));
    int16_t expected_gear = (gear < 594U) ? 1 : ((gear <= 1394U) ? 2 : 3);
    assert(Elrs.E == expected_gear && Elrs.F == expected_gear && Elrs.C == expected_gear);
}

static void Check_Mode_Controls(uint16_t ch5, uint16_t ch8, uint16_t gear, uint16_t ch10,
                                int dm, int claw, bool flip)
{
    Send_Mode_Controls(ch5, ch8, gear, ch10);
    dm_action = 0;
    sky_claw_action = 0;
    ground_claw_action = 0;
    flip_action = false;
    suction_action = 0;
    ground_suction_action = 0;
    remote_run();
    int expected_suction = (ch10 > 992U) ? 1 : -1;
    if (REMOTE_MODE == REMOTE_SKY_MODE)
    {
        assert(sky_claw_action == (claw > 0 ? 1 : 0) && ground_claw_action == 0);
        assert(dm_action == dm && flip_action == flip);
        assert(suction_action == expected_suction && ground_suction_action == 0);
    }
    else
    {
        assert(sky_claw_action == 0 && ground_claw_action == claw);
        assert(dm_action == 0 && !flip_action);
        assert(suction_action == 0 && ground_suction_action == expected_suction);
    }
}

static void Check_Sky_Only(void)
{
    unsigned int previous_sends = send_calls;
    unsigned int previous_sky_inits = sky_inits;
    unsigned int previous_ground_inits = ground_inits;
    unsigned int previous_zero_calls = sky_zero_calls;
    dm_action = 0;
    sky_claw_action = 0;
    ground_claw_action = 0;
    suction_action = 0;
    ground_suction_action = 0;
    flip_action = false;

    remote_sky_only_init();
    assert(sky_inits == previous_sky_inits + 1U && ground_inits == previous_ground_inits);
    remote_run();
    assert(dm_action == 0 && sky_claw_action == 0 && !flip_action);

    /* 首帧和之后持续保持高位的开关都不能启动电机。 */
    Send_Mode_Controls(1811U, 1811U, 1811U, 1811U);
    Run_Channels(0, 0, 500, 500);
    Run_Channels(0, 0, 500, 500);
    assert(dm_action == 0 && sky_claw_action == 0 && !flip_action);
    assert(sky_zero_calls == previous_zero_calls);

    Send_Mode_Controls(172U, 172U, 992U, 1811U);
    remote_run();
    assert(dm_action == 0 && sky_claw_action == 0 && !flip_action);
    Send_Mode_Controls(1811U, 1811U, 1811U, 1811U);
    Run_Channels(0, 0, 500, 500);
    assert(dm_action == 1 && sky_claw_action == 1 && flip_action);
    assert(send_calls == previous_sends && ground_claw_action == 0);
    assert(suction_action == 0 && ground_suction_action == 0);
    Check_Wheels(0, 0, 0, 0);
}

static void Feed_Motor(uint8_t id, int16_t speed)
{
    BSP_CAN_Frame_t frame = {.id = 0x200U + id, .length = 8U};
    frame.data[2] = (uint8_t)((uint16_t)speed >> 8);
    frame.data[3] = (uint8_t)speed;
    assert(callbacks[REMOTE_CAN] != NULL);
    callbacks[REMOTE_CAN](REMOTE_CAN, &frame);
}

static void Check_Motors(const int16_t expected[4])
{
    DJI_Motor_t *const motors[] =
    {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    const uint8_t ids[] = {REMOTE_LF_ID, REMOTE_RF_ID, REMOTE_RB_ID, REMOTE_LB_ID};

    for (unsigned int index = 0U; index < 4U; index++)
    {
        assert(ids[index] >= 1U && ids[index] <= 8U);
        DJI_Motor_t *motor = motors[ids[index] - 1U];
        assert(motor->target_speed == expected[index]);
        assert((motor->current_out > 0) == (expected[index] > 0));
        assert((motor->current_out < 0) == (expected[index] < 0));

        const BSP_CAN_Frame_t *frame = &sent_frames[ids[index] <= 4U ? 0U : 1U];
        unsigned int slot = (ids[index] - 1U) % 4U;
        int16_t output = (int16_t)(((uint16_t)frame->data[slot * 2U] << 8) |
                                  frame->data[slot * 2U + 1U]);
        assert(output == motor->current_out);
    }
}

int main(void)
{
    DJI_Motor_Init();
    remote_init();
    assert(receive_starts == 1U && send_calls == 0U);
    assert(sky_inits == (REMOTE_MODE == REMOTE_SKY_MODE ? 1U : 0U));
    assert(sky_grip_inits == 0U);
    assert(ground_inits == (REMOTE_MODE == REMOTE_SKY_MODE ? 0U : 1U));

    remote_run();
    assert(sky_claw_action == 0 && sky_grip_inits == 0U && sky_zero_calls == 0U);
    assert(dm_action == 0);

    /* 天空等待开关动作，CH5 第一次上升沿转出，CH8 切换夹取和张开。 */
    Check_Mode_Controls(1042U, 1042U, 172U, 992U, 0, 0, false);
    Check_Mode_Controls(1043U, 1042U, 1394U, 993U, 1, 0, false);
    Check_Mode_Controls(1811U, 1043U, 1395U, 992U, 1, 1, true);
    Check_Mode_Controls(172U, 1811U, 992U, 1811U, 1, 1, true);
    Check_Mode_Controls(1811U, 172U, 172U, 991U, -1, 1, true);
    assert(sky_grip_inits == 0U);
    assert(sky_zero_calls == 0U);
    Check_Mode_Controls(1811U, 1811U, 1811U, 172U, -1, -1, true);
    Check_Mode_Controls(1811U, 1811U, 1811U, 172U, -1, -1, true);
    Check_Mode_Controls(172U, 172U, 992U, 993U, -1, -1, true);
    Check_Mode_Controls(1811U, 1811U, 992U, 991U, 1, 1, true);
    assert(sky_grip_inits == (REMOTE_MODE == REMOTE_SKY_MODE ? 1U : 0U));
    assert(sky_zero_calls == (REMOTE_MODE == REMOTE_SKY_MODE ? 3U : 0U));

    /* CH5～CH8 切换时，底盘静止和移动的目标均不受影响。 */
    for (int16_t gear = 1; gear <= 3; gear++)
    {
        Elrs.A = (gear == 3);
        Elrs.E = gear;
        Elrs.F = 4 - gear;
        Elrs.B = (gear == 3);
        Run_Channels(0, 0, 0, 0);
        Check_Wheels(0, 0, 0, 0);
        Run_Channels(0, 0, 500, -300);
        Check_Wheels(200, -800, 200, -800);
    }

    /* CH3 前后，CH2 只前进，CH4 左右平移。 */
    Run_Channels(0, 0, 500, 0);
    assert(remote_chassis.vx == 0 && remote_chassis.vy == 500 && remote_chassis.vw == 0);
    Check_Wheels(500, -500, 500, -500);
    Run_Channels(0, 800, -500, 0);
    Check_Wheels(-500, 500, -500, 500);
    Run_Channels(0, 500, 0, 0);
    Check_Wheels(500, -500, 500, -500);
    Run_Channels(0, -500, 0, 0);
    Check_Wheels(0, 0, 0, 0);
    Run_Channels(0, 0, 0, 500);
    Check_Wheels(500, 500, 500, 500);
    Run_Channels(0, 0, 0, -500);
    Check_Wheels(-500, -500, -500, -500);
    Run_Channels(800, 0, 0, 0);
    Check_Wheels(0, 0, 0, 0);
    Run_Channels(800, 700, 500, -300);
    assert(remote_chassis.vx == -300 && remote_chassis.vy == 500 && remote_chassis.vw == 0);
    Check_Wheels(200, -800, 200, -800);

    test_irq_mask = 1U;
    remote_run();
    assert(test_irq_mask == 1U);
    test_irq_mask = 0U;
    assert(receive_starts == 1U);
    uart_rx(NULL, 0U);
    assert(!RC_HasFrame());
    remote_run();
    assert(receive_starts == 2U);

    if (REMOTE_LF_ID == 0U && REMOTE_RF_ID == 0U && REMOTE_RB_ID == 0U && REMOTE_LB_ID == 0U)
    {
        assert(send_calls == 0U);
        Check_Sky_Only();
        puts("Remote channel mapping and unconfigured wheel checks passed");
        return 0;
    }

    /* 无反馈时只发送零输出，不能直接按摇杆目标启动。 */
    assert(send_calls > 0U);
    const int16_t stopped[] = {0, 0, 0, 0};
    Check_Motors(stopped);

    const uint8_t ids[] = {REMOTE_LF_ID, REMOTE_RF_ID, REMOTE_RB_ID, REMOTE_LB_ID};
    for (unsigned int index = 0U; index < 4U; index++)
    {
        Feed_Motor(ids[index], 0);
    }
    Run_Channels(800, 700, 500, -300);
    const int16_t combined[] = {200, -800, 200, -800};
    Check_Motors(combined);

    Run_Channels(0, 0, 0, 0);
    Run_Channels(0, 0, 0, 0);                    //零反馈下等速度环微分项消退
    Check_Motors(stopped);

    /* 回中目标为零，电机仍有转速时，速度环输出制动力。 */
    Feed_Motor(REMOTE_LF_ID, 100);
    Run_Channels(0, 0, 0, 0);
    DJI_Motor_t *const motors[] =
    {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    assert(motors[REMOTE_LF_ID - 1U]->target_speed == 0);
    assert(motors[REMOTE_LF_ID - 1U]->current_out < 0);
    Check_Sky_Only();
    puts("Remote mecanum and CAN routing checks passed");
}
