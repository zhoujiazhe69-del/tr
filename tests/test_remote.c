#include <assert.h>
#include <stdio.h>

#include "Arm_control.h"
#include "bsp_suction.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "chassis_control.h"
#include "lift.h"
#include "remote.h"
#include "remote_revice.h"
#include "dji_motor.h"

uint32_t test_irq_mask;

static BSP_UART_RxCallback uart_rx;
static unsigned int receive_starts;
static bool error_during_start;
static unsigned int sky_inits;
static unsigned int sky_stops;
static unsigned int lift_holds;
static unsigned int first_lift_holds;
static unsigned int ground_stops;
static BSP_CAN_Status_e stop_status = BSP_CAN_OK;
static unsigned int sky_grip_inits;
static unsigned int sky_zero_calls;
static unsigned int ground_inits;
static unsigned int lift_inits;
static BSP_CAN_Status_e lift_status = BSP_CAN_OK;
static unsigned int sky_standby_calls;
static unsigned int ground_standby_calls;
static unsigned int lift_standby_calls;
static unsigned int first_lift_calls;
static float first_lift_target;
static bool first_lift_arrived;
static bool first_lift_at_zero;
static unsigned int lift_calls;
static Lift2_Level_e lift_level;
static int32_t lift_target;
static int dm_action;        // 1 转出，-1 返回
static int sky_claw_action;  // 1 夹取，-1 松开
static bool sky_gripped      = true;
static bool sky_opened       = true;
static bool sky_down_arrived = true;
static bool sky_up_arrived   = true;
static uint32_t tick_ms;
static int ground_claw_action;
static int ball_claw_action;
static bool ball_configured;
static bool claw_holding = true;
static bool flip_action;
static int32_t flip_steps;
static int suction_action;  // 1 吸合，-1 断开
static int ball_suction_action;
static int ground_suction_action;
static unsigned int send_calls;
static BSP_CAN_Frame_t sent_frames[3];  // 0x200、0x1FF、0x2FF
static BSP_CAN_RxCallback_t callbacks[BSP_CAN_BUS_COUNT];

BSP_Status BSP_UART_StartReceive(BSP_UART_Id uart, BSP_UART_RxCallback callback)
{
    assert(uart == BSP_UART_REMOTE && callback != NULL);
    uart_rx = callback;
    receive_starts++;
    if (error_during_start)
    {
        callback(NULL, 0U);
    }
    return BSP_OK;
}

void sky_init(void)
{
    sky_inits++;
    flip_steps = 0;
}

BSP_CAN_Status_e sky_stop(void)
{
    sky_stops++;
    return stop_status;
}

void sky_grip_init(void)
{
    sky_grip_inits++;
}

uint32_t BSP_GetTickMs(void)
{
    return tick_ms;
}

void sky_grip(float speed)
{
    assert(speed >= 0.0f);
    sky_claw_action = (speed > 0.0f) ? 1 : 0;
}

bool sky_home(void)
{
    sky_claw_action = 1;
    return sky_gripped;
}

bool sky_grip_confirm_zero(void)
{
    sky_zero_calls++;
    return sky_opened;
}

bool sky_dm_at_target(bool forward, float tolerance_rad)
{
    assert(tolerance_rad == 0.1f);
    return forward ? sky_up_arrived : sky_down_arrived;
}

void sky_flip_pause(void)
{
    flip_action = false;
}

void sky_dm_standby(void)
{
    sky_standby_calls++;
}

void ground_dm_standby(void)
{
    ground_standby_calls++;
}

void first_lift_standby(void)
{
    lift_standby_calls++;
}

void sky_dm_hold_position(void)
{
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

BSP_CAN_Status_e lift_init(void)
{
    lift_inits++;
    return lift_status;
}

void first_lift_hold(void)
{
    first_lift_holds++;
}

void second_lift_hold(void)
{
    lift_holds++;
}

void first_lift(float angle)
{
    first_lift_calls++;
    first_lift_target = angle;
}

bool first_lift_at_target(float angle_rad, float tolerance_rad)
{
    assert(tolerance_rad == 0.2f);
    if (angle_rad == LIFT1_LOW_RAD)
    {
        return first_lift_at_zero;
    }
    assert(angle_rad == LIFT1_MID_RAD || angle_rad == 2.4f);
    return first_lift_arrived;
}

bool second_lift_run(Lift2_Level_e level, int32_t target_ecd)
{
    lift_calls++;
    lift_level  = level;
    lift_target = target_ecd;
    return true;
}

BSP_CAN_Status_e ground_dm_pause(void)
{
    ground_stops++;
    return stop_status;
}

void ground_grip(float speed)
{
    assert(speed == GROUND_MAX_SPEED);
    ground_claw_action = 1;
}

void ground_grip_to(float speed, float angle_rad)
{
    assert(speed == GROUND_MAX_SPEED && angle_rad == 0.0f);
    ground_claw_action = 1;
}

void ground_release(void)
{
    ground_claw_action = -1;
}

bool ball_grip(bool close)
{
    ball_claw_action = close ? 1 : -1;
    return ball_configured;
}

bool ground_grip_holding(void)
{
    return claw_holding;
}

void sky_flip_run(int32_t step_delta)
{
    flip_steps += step_delta;
    flip_action = flip_steps != 0;
}

void sky_flip_return(void)
{
    assert(suction_action == 1);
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

BSP_Status bsp_ball_suction_grip(void)
{
    ball_suction_action = 1;
    return BSP_OK;
}

BSP_Status bsp_ball_suction_release(void)
{
    ball_suction_action = -1;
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

static void Run_Remote_Cycle(void)
{
    const unsigned int before = send_calls;
    DJI_Motor_BeginCycle();
    remote_run();
    assert(send_calls == before);
    assert(DJI_Motor_EndCycle() == BSP_CAN_OK);
}

static void Check_Wheels(int16_t lf, int16_t rf, int16_t rb, int16_t lb)
{
    assert(remote_chassis.lf_speed == lf);
    assert(remote_chassis.rf_speed == rf);
    assert(remote_chassis.rb_speed == rb);
    assert(remote_chassis.lb_speed == lb);
}

static void Check_Wheel_Limits(void)
{
    int16_t lf = 0;
    int16_t rf = 0;
    int16_t rb = 0;
    int16_t lb = 0;

    Wheel_Control(199, 0, 0, &lf, &rf, &rb, &lb);
    assert(lf == 0 && rf == 0 && rb == 0 && lb == 0);
    Wheel_Control(-200, 0, 0, &lf, &rf, &rb, &lb);
    assert(lf == -200 && rf == -200 && rb == -200 && lb == -200);

    Wheel_Control(8000, 16000, 0, &lf, &rf, &rb, &lb);
    assert(lf == 16384 && rf == -5461 && rb == 16384 && lb == -5461);
}

static void Run_Channels(int16_t ch1, int16_t ch2, int16_t ch3, int16_t ch4)
{
    Elrs.ch[0] = ch1;
    Elrs.ch[1] = ch2;
    Elrs.ch[2] = ch3;
    Elrs.ch[3] = ch4;
    Run_Remote_Cycle();
    assert(test_irq_mask == 0U);
}

static void Send_Mode_Controls(uint16_t ch5, uint16_t ch6, uint16_t ch7,
                               uint16_t ch8, uint16_t ch9, uint16_t ch10)
{
    uint8_t frame[26]         = { 0xC8U, 0x18U, 0x16U };
    const uint16_t channels[] = { 960U, 992U, 992U, 992U, ch5, ch6, ch7, ch8, ch9, ch10 };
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
    int16_t expected_ch6 = (ch6 < 594U) ? 1 : ((ch6 <= 1394U) ? 2 : 3);
    int16_t expected_ch9 = (ch9 < 594U) ? 1 : ((ch9 <= 1394U) ? 2 : 3);
    int16_t expected_ch7 = (ch7 < 594U) ? 1 : ((ch7 <= 1394U) ? 2 : 3);
    assert(Elrs.E == expected_ch6 && Elrs.C == expected_ch9 && Elrs.F == expected_ch7);
}

static void Run_Mode(uint16_t ch5, uint16_t ch6, uint16_t ch7, uint16_t ch8, uint16_t ch9, uint16_t ch10)
{
    Send_Mode_Controls(ch5, ch6, ch7, ch8, ch9, ch10);
    dm_action             = 0;
    sky_claw_action       = 0;
    ground_claw_action    = 0;
    ball_claw_action      = 0;
    flip_action           = false;
    suction_action        = 0;
    ball_suction_action   = 0;
    ground_suction_action = 0;
    Run_Remote_Cycle();
    assert(ground_suction_action == 0);
}

static void Check_Mode_Controls(void)
{
    /* CH6 正档进入天空。首帧只记录开关位置。 */
    Run_Mode(1811U, 1395U, 1811U, 1811U, 1811U, 172U);
    assert(dm_action == 0 && !flip_action && sky_claw_action == 0 && suction_action == -1);
    Run_Mode(1042U, 1811U, 992U, 1042U, 1394U, 992U);
    assert(dm_action == 0 && !flip_action && sky_claw_action == 0 && suction_action == -1);
    Run_Mode(1043U, 1811U, 1811U, 1043U, 1395U, 991U);
    assert(dm_action == 1 && flip_action && sky_claw_action == 1 && suction_action == -1);
    Run_Mode(172U, 1811U, 992U, 172U, 172U, 992U);
    assert(dm_action == 1 && flip_action && sky_claw_action == 1);
    Run_Mode(1811U, 1811U, 1811U, 172U, 1811U, 172U);
    assert(dm_action == -1 && sky_grip_inits == 1U && sky_zero_calls == 1U);
    assert(lift_calls == 0U && first_lift_calls == 0U);
    assert(ground_claw_action == 0);

    /* 切到大地后天空继续保持，CH9、CH10 不单独驱动大地机构。 */
    Run_Mode(1811U, 593U, 172U, 1811U, 1811U, 1811U);
    assert(sky_stops == 0U && suction_action == 1 && dm_action == -1 && flip_action);
    Run_Mode(172U, 172U, 992U, 172U, 1394U, 1803U);
    Run_Mode(172U, 172U, 1811U, 172U, 1395U, 172U);
    assert(ground_claw_action == 0 && ball_claw_action == 0);
    assert(lift_calls == 0U && first_lift_calls == 0U);

    const unsigned int previous_calls = lift_calls;
    const unsigned int previous_first = first_lift_calls;
    Run_Mode(172U, 594U, 992U, 172U, 1811U, 992U);
    assert(ground_stops == 1U && first_lift_holds == 0U);
    assert(lift_calls == previous_calls + 1U && lift_target == (LIFT2_LEVEL_3_ECD + 1) / 2);
    Run_Mode(1811U, 992U, 1811U, 1811U, 1811U, 172U);
    assert(ball_claw_action == 0 && ground_claw_action == 0);
    assert(lift_calls == previous_calls + 2U && lift_target == 0);
    assert(first_lift_target == LIFT1_HIGH_RAD && flip_steps == 2);
    assert(suction_action == 1 && ball_suction_action == 1 && dm_action == -1 && flip_action);

    /* 未标定的球夹爪没有开合目标。 */
    Run_Mode(172U, 992U, 172U, 172U, 992U, 172U);
    assert(suction_action == 1 && ball_suction_action == -1 && first_lift_target == LIFT1_MID_RAD);
    assert(flip_steps == 2);
    Run_Mode(172U, 1394U, 172U, 172U, 1811U, 992U);
    assert(ball_claw_action == 1 && ground_claw_action == 0);
    Run_Mode(172U, 992U, 172U, 172U, 1811U, 992U);
    assert(ball_claw_action == 0 && ground_claw_action == 0);

    ball_configured = true;
    Run_Mode(172U, 992U, 172U, 172U, 1394U, 172U);
    Run_Mode(172U, 992U, 992U, 172U, 1395U, 992U);
    assert(ball_claw_action == 1 && ground_claw_action == 0 && dm_action == -1 && flip_action);
    assert(flip_steps == 2);
    assert(first_lift_calls == previous_first + 7U && first_lift_target == LIFT1_MID_RAD);
    assert(first_lift_holds == 0U);
    assert(lift_calls == previous_calls + 7U);

    stop_status = BSP_CAN_BUSY;
    Run_Mode(1811U, 1395U, 1811U, 1811U, 1811U, 172U);
    assert(ground_stops == 2U && suction_action == 0);
    stop_status = BSP_CAN_OK;
    Run_Mode(172U, 1395U, 172U, 172U, 1811U, 172U);
    assert(ground_stops == 3U && first_lift_holds == 2U);
    Run_Mode(172U, 1811U, 992U, 172U, 1811U, 1811U);
    /* 交接重试期间记住 CH5、CH8 和 CH7 低档的请求，回中后仍会执行。 */
    assert(suction_action == -1 && ball_suction_action == 0 && flip_steps == 1);
    assert(dm_action == 1 && sky_zero_calls > 1U);
    Run_Mode(1811U, 1811U, 992U, 172U, 1811U, 1811U);
    assert(dm_action == -1 && flip_steps == 1);
    Run_Mode(1811U, 1811U, 992U, 172U, 1811U, 1811U);
    assert(dm_action == -1);
    assert(lift_calls == previous_calls + 7U);

    /* 返回大地后旧夹取动作清除，CH10 不再给定二级目标。 */
    Run_Mode(172U, 172U, 992U, 172U, 1811U, 992U);
    assert(ground_claw_action == 0 && ball_claw_action == 0 && lift_calls == previous_calls + 7U);
    assert(sky_inits == 1U && ground_inits == 1U && lift_inits == 1U);
}

static void Check_Lift_Controls(void)
{
    const uint16_t gears[] = { 172U, 992U, 1811U };
    const float angles[]   = { 0.0f, 3.5f, 8.0f };

    /* 球夹爪张开后，用模拟 CRSF 帧逐计数覆盖两级目标。 */
    ball_configured = true;
    Run_Mode(172U, 992U, 172U, 172U, 172U, 992U);
    Run_Mode(172U, 992U, 172U, 172U, 172U, 992U);
    Run_Mode(172U, 992U, 172U, 172U, 1811U, 992U);
    Run_Mode(172U, 992U, 172U, 172U, 172U, 992U);
    Run_Mode(172U, 992U, 172U, 172U, 1811U, 992U);
    assert(ball_claw_action == -1 && first_lift_target == LIFT1_LOW_RAD);
    for (int offset = -821; offset <= 820; offset++)
    {
        const uint16_t ch10  = (uint16_t)(992 + offset);
        const int bounded    = offset < -820 ? -820 : (offset > 819 ? 819 : offset);
        const double span    = bounded < 0 ? 820.0 : 819.0;
        const int32_t target = (int32_t)(LIFT2_LEVEL_3_ECD * (1.0 + bounded / span) / 2.0 + 0.500000001);
        for (unsigned int j = 0U; j < 3U; j++)
        {
            const unsigned int previous_first = first_lift_calls;
            const unsigned int previous_calls = lift_calls;
            Run_Mode(172U, 992U, gears[j], 172U, 992U, ch10);
            assert(suction_action == 1 && flip_action && flip_steps == 1 && ball_claw_action == -1);
            assert(first_lift_calls == previous_first + 1U && first_lift_target == angles[j]);
            assert(lift_calls == previous_calls + 1U && lift_target == target);
            assert(lift_level == (target == 0 ? LIFT2_LEVEL_1 : LIFT2_LEVEL_3));
        }
    }
    assert(ground_stops == 4U && lift_inits == 1U);
}

static void Check_Shared_Lifts(void)
{
    uart_rx(NULL, 0U);
    remote_arm_init();
    const unsigned int previous_first_holds = first_lift_holds;
    const unsigned int previous_lift_holds  = lift_holds;
    const unsigned int previous_first       = first_lift_calls;

    Run_Mode(172U, 992U, 992U, 172U, 992U, 1811U);
    assert(first_lift_target == LIFT1_MID_RAD && lift_target == LIFT2_LEVEL_3_ECD);
    const unsigned int previous_lifts = lift_calls;

    /* 在球模式中，二级继续跟随 CH10。 */
    Run_Mode(172U, 992U, 992U, 172U, 992U, 172U);
    assert(first_lift_holds == previous_first_holds && lift_holds == previous_lift_holds);
    assert(first_lift_calls == previous_first + 2U && first_lift_target == LIFT1_MID_RAD);
    assert(lift_calls == previous_lifts + 1U && lift_target == 0);
    Run_Mode(172U, 992U, 172U, 172U, 992U, 1811U);
    assert(first_lift_calls == previous_first + 3U && first_lift_holds == previous_first_holds);
    assert(first_lift_target == LIFT1_MID_RAD && lift_calls == previous_lifts + 2U);
    assert(lift_target == LIFT2_LEVEL_3_ECD);
    Run_Mode(172U, 992U, 1811U, 172U, 992U, 172U);
    assert(first_lift_target == LIFT1_HIGH_RAD && lift_calls == previous_lifts + 3U && lift_target == 0);

    /* 进天空后一级保持高度，CH7 和 CH10 的拨动都不控制吸盘。 */
    Run_Mode(172U, 1811U, 1811U, 172U, 992U, 172U);
    const unsigned int sky_first = first_lift_calls;
    assert(first_lift_holds == previous_first_holds + 1U);
    Run_Mode(172U, 1811U, 1811U, 172U, 992U, 172U);
    assert(suction_action == -1 && first_lift_calls == sky_first && lift_calls == previous_lifts + 3U);
    Run_Mode(172U, 1811U, 1811U, 172U, 992U, 1811U);
    assert(suction_action == -1 && first_lift_calls == sky_first && lift_calls == previous_lifts + 3U);
    Run_Mode(172U, 1811U, 992U, 172U, 992U, 1811U);
    assert(suction_action == -1 && first_lift_calls == sky_first);
    Run_Mode(172U, 1811U, 172U, 172U, 992U, 1811U);
    assert(suction_action == -1 && first_lift_calls == sky_first);

    /* 切回大地后吸盘保持，两级抬升保持现有高度。 */
    Run_Mode(172U, 172U, 172U, 172U, 992U, 1811U);
    assert(suction_action == -1 && first_lift_calls == sky_first);
    assert(lift_calls == previous_lifts + 3U);
    assert(first_lift_holds == previous_first_holds + 6U);
    assert(lift_holds == previous_lift_holds + 6U);
}

static void Check_Arm_Only(void)
{
    const unsigned int previous_sends = send_calls;
    const unsigned int previous_lifts = lift_calls;
    lift_status                       = BSP_CAN_OK;
    ball_configured                   = true;
    uart_rx(NULL, 0U);
    remote_arm_init();

    /* 配置了四轮 ID 时，推动摇杆也不能发送底盘指令。 */
    Run_Channels(0, 400, 600, -500);
    Check_Wheels(0, 0, 0, 0);
    assert(lift_calls == previous_lifts);

    Run_Mode(172U, 172U, 992U, 172U, 992U, 1811U);
    Run_Mode(172U, 172U, 992U, 172U, 1811U, 172U);
    assert(ground_claw_action == 0 && lift_calls == previous_lifts);

    /* 进入球模式时即使夹爪交接需重试，一级也拦截回零。 */
    const unsigned int previous_first = first_lift_calls;
    stop_status                       = BSP_CAN_BUSY;
    Run_Mode(172U, 992U, 172U, 172U, 992U, 992U);
    assert(first_lift_calls == previous_first + 1U && first_lift_target == LIFT1_MID_RAD);
    assert(ground_claw_action == 0 && ball_claw_action == 0 && lift_calls == previous_lifts + 1U);
    stop_status = BSP_CAN_OK;
    Run_Mode(172U, 992U, 172U, 172U, 992U, 992U);
    Run_Mode(172U, 992U, 172U, 172U, 992U, 992U);
    claw_holding = false;
    Run_Mode(172U, 992U, 172U, 1811U, 1811U, 992U);
    assert(ball_claw_action == 1 && ground_claw_action == 0);
    assert(ball_suction_action == 1 && suction_action == 0 && dm_action == 0);
    assert(first_lift_target == LIFT1_MID_RAD);
    claw_holding = true;
    Run_Mode(1811U, 992U, 172U, 172U, 1811U, 992U);
    assert(first_lift_target == LIFT1_MID_RAD && ball_suction_action == -1);
    Run_Mode(172U, 992U, 172U, 172U, 992U, 992U);
    Run_Mode(172U, 992U, 172U, 172U, 1811U, 992U);
    assert(ball_claw_action == -1 && ground_claw_action == 0);
    assert(first_lift_target == LIFT1_LOW_RAD);

    /* 从球切回大地时，CH9 和两级抬升旋钮均不再触发独立动作。 */
    const unsigned int lift_calls_before_ground  = lift_calls;
    const unsigned int first_calls_before_ground = first_lift_calls;
    Run_Mode(172U, 172U, 172U, 172U, 1811U, 1811U);
    Run_Mode(172U, 172U, 992U, 172U, 992U, 992U);
    Run_Mode(172U, 172U, 992U, 172U, 1811U, 172U);
    assert(ground_claw_action == 0 && ball_claw_action == 0);
    assert(lift_calls == lift_calls_before_ground && first_lift_calls == first_calls_before_ground);
    const unsigned int lifts_before_sky = lift_calls;

    Run_Mode(172U, 1811U, 172U, 172U, 992U, 992U);
    Run_Mode(172U, 1811U, 172U, 172U, 992U, 992U);
    Run_Mode(1811U, 1811U, 1811U, 1811U, 1811U, 172U);
    assert(dm_action == 1 && flip_action && sky_claw_action == 1 && suction_action == -1);
    Run_Channels(0, -400, -600, 500);
    Check_Wheels(0, 0, 0, 0);
    assert(send_calls == previous_sends && lift_calls == lifts_before_sky);
}

static void Check_Sky_Only(void)
{
    unsigned int previous_sends        = send_calls;
    unsigned int previous_sky_inits    = sky_inits;
    unsigned int previous_ground_inits = ground_inits;
    unsigned int previous_lift_inits   = lift_inits;
    unsigned int previous_first        = first_lift_calls;
    unsigned int previous_lift_calls   = lift_calls;
    unsigned int previous_zero_calls   = sky_zero_calls;
    dm_action                          = 0;
    sky_claw_action                    = 0;
    ground_claw_action                 = 0;
    suction_action                     = 0;
    ground_suction_action              = 0;
    flip_action                        = false;

    remote_sky_only_init();
    assert(sky_inits == previous_sky_inits + 1U && ground_inits == previous_ground_inits);
    Run_Remote_Cycle();
    assert(dm_action == 0 && sky_claw_action == 0 && !flip_action);
    assert(suction_action == 0 && ground_suction_action == 0);

    /* 首帧开关均处于高档时，气泵关闭且电机不动作。 */
    Send_Mode_Controls(1811U, 1811U, 1811U, 1811U, 1811U, 1811U);
    Run_Channels(0, 0, 500, 500);
    assert(suction_action == -1 && ground_suction_action == 0);
    Run_Channels(0, 0, 500, 500);
    assert(dm_action == 0 && sky_claw_action == 0 && !flip_action);
    assert(sky_zero_calls == previous_zero_calls);

    Send_Mode_Controls(172U, 992U, 992U, 172U, 992U, 992U);
    Run_Remote_Cycle();
    assert(suction_action == -1 && ground_suction_action == 0);
    assert(dm_action == 0 && sky_claw_action == 0 && !flip_action);
    /* 只拨 CH9 进入第 3 档即可夹取，保持第 3 档不重复切换，也不触发翻转。 */
    Send_Mode_Controls(172U, 992U, 992U, 172U, 1395U, 992U);
    Run_Remote_Cycle();
    assert(sky_claw_action == 1 && !flip_action);
    Run_Remote_Cycle();
    assert(sky_zero_calls == previous_zero_calls && !flip_action);

    /* 退出第 3 档保持夹取，再拨入才张开确认零点。 */
    Send_Mode_Controls(172U, 992U, 992U, 172U, 1394U, 992U);
    sky_claw_action = 0;
    Run_Remote_Cycle();
    assert(sky_claw_action == 1 && !flip_action);
    Send_Mode_Controls(172U, 992U, 992U, 172U, 1811U, 992U);
    sky_claw_action = 0;
    Run_Remote_Cycle();
    assert(sky_claw_action == 0 && sky_zero_calls == previous_zero_calls + 1U && !flip_action);
    /* CH8 关泵，夹爪继续张开。 */
    Send_Mode_Controls(172U, 992U, 992U, 1811U, 172U, 992U);
    Run_Remote_Cycle();
    assert(!flip_action && sky_claw_action == 0 && sky_zero_calls == previous_zero_calls + 2U);
    Send_Mode_Controls(1811U, 1811U, 1811U, 1811U, 1811U, 993U);
    Run_Channels(0, 0, 500, 500);
    assert(dm_action == 1 && sky_claw_action == 1 && flip_action);
    assert(send_calls == previous_sends && ground_claw_action == 0);
    assert(suction_action == -1 && ground_suction_action == 0);
    assert(flip_steps == 1);
    Run_Mode(172U, 1811U, 992U, 172U, 1811U, 172U);
    Run_Mode(1811U, 1811U, 1811U, 172U, 1811U, 1811U);
    assert(dm_action == -1 && suction_action == 1 && flip_steps == 2);
    Run_Mode(1811U, 1811U, 1811U, 172U, 1811U, 1811U);
    assert(suction_action == 1 && flip_steps == 2);
    Run_Mode(1811U, 1811U, 992U, 1811U, 1811U, 1811U);
    assert(dm_action == -1 && suction_action == -1 && flip_steps == 2);
    for (int32_t expected = 1; expected >= -1; expected--)
    {
        Run_Mode(1811U, 1811U, 992U, 172U, 1811U, 991U);
        Run_Mode(1811U, 1811U, 172U, 172U, 1811U, 991U);
        Run_Remote_Cycle();
        assert(flip_steps == expected);
    }
    assert(lift_inits == previous_lift_inits && lift_calls == previous_lift_calls);
    assert(first_lift_calls == previous_first);
    Check_Wheels(0, 0, 0, 0);
}

static void Feed_Motor(uint8_t id, int16_t speed)
{
    BSP_CAN_Frame_t frame = { .id = 0x200U + id, .length = 8U };
    frame.data[2]         = (uint8_t)((uint16_t)speed >> 8);
    frame.data[3]         = (uint8_t)speed;
    assert(callbacks[REMOTE_CAN] != NULL);
    callbacks[REMOTE_CAN](REMOTE_CAN, &frame);
}

static void Check_Motors(const int16_t expected[4])
{
    DJI_Motor_t *const motors[] = {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    const uint8_t ids[] = { REMOTE_LF_ID, REMOTE_RF_ID, REMOTE_RB_ID, REMOTE_LB_ID };

    for (unsigned int index = 0U; index < 4U; index++)
    {
        assert(ids[index] >= 1U && ids[index] <= 8U);
        DJI_Motor_t *motor = motors[ids[index] - 1U];
        assert(motor->target_speed == expected[index]);
        assert((motor->current_out > 0) == (expected[index] > 0));
        assert((motor->current_out < 0) == (expected[index] < 0));

        const BSP_CAN_Frame_t *frame = &sent_frames[ids[index] <= 4U ? 0U : 1U];
        unsigned int slot            = (ids[index] - 1U) % 4U;
        int16_t output               = (int16_t)(((uint16_t)frame->data[slot * 2U] << 8) |
                                   frame->data[slot * 2U + 1U]);
        assert(output == motor->current_out);
    }
}

Ground_Grip_State_e ground_grip_state;
static float box_angle;
static uint32_t box_rx_ms;

bool grip_dm_at_target(float angle_rad, float tolerance_rad)
{
    assert(tolerance_rad == 0.05f);
    return (box_angle >= angle_rad - tolerance_rad) && (box_angle <= angle_rad + tolerance_rad);
}

bool ground_grip_position(float *angle_rad, uint32_t *rx_ms)
{
    *angle_rad = box_angle;
    *rx_ms     = box_rx_ms;
    return true;
}

static void Check_Sky_Pickup(void)
{
    const unsigned int previous_grip_inits = sky_grip_inits;
    const unsigned int previous_zero_calls = sky_zero_calls;
    sky_gripped                            = false;
    sky_down_arrived                       = false;
    sky_opened                             = false;
    sky_up_arrived                         = false;
    dm_action                              = 0;

    arm_sky_pick_init();
    assert(arm_sky_pick_run() == ARM_SKY_IDLE && suction_action == -1);
    assert(arm_sky_pick_start() && !arm_sky_pick_start());
    assert(arm_sky_flip_add(2) && arm_sky_flip_add(-1));
    assert(arm_sky_pick_run() == ARM_SKY_GRIPPING);
    assert(sky_claw_action == 1 && dm_action == 0 && suction_action == -1 && !flip_action);

    sky_gripped = true;
    assert(arm_sky_pick_run() == ARM_SKY_LOWERING);
    assert(dm_action == -1 && suction_action == 1 && !flip_action);
    assert(arm_sky_pick_run() == ARM_SKY_LOWERING && sky_grip_inits == previous_grip_inits);

    sky_down_arrived = true;
    assert(arm_sky_pick_run() == ARM_SKY_OPENING && sky_grip_inits == previous_grip_inits + 1U);
    assert(arm_sky_pick_run() == ARM_SKY_OPENING && sky_zero_calls == previous_zero_calls + 1U);
    tick_ms += 3000U;
    assert(arm_sky_pick_run() == ARM_SKY_OPENING && dm_action == -1 && !flip_action);

    sky_opened = true;
    tick_ms    = UINT32_MAX - 500U;
    assert(arm_sky_pick_run() == ARM_SKY_WAITING);
    tick_ms += 1999U;
    assert(arm_sky_pick_run() == ARM_SKY_WAITING && dm_action == -1 && !flip_action);
    tick_ms++;
    assert(arm_sky_pick_run() == ARM_SKY_RAISING && dm_action == 1);
    assert(arm_sky_pick_run() == ARM_SKY_RAISING && flip_steps == 0 && suction_action == 1);

    sky_up_arrived = true;
    assert(arm_sky_pick_run() == ARM_SKY_READY && flip_steps == 1 && suction_action == 1);
    tick_ms += 60000U;
    assert(arm_sky_pick_run() == ARM_SKY_READY && flip_steps == 1 && suction_action == 1);
    arm_sky_suction_set(false);
    assert(arm_sky_flip_add(-2));
    assert(arm_sky_pick_run() == ARM_SKY_READY && flip_steps == -1 && suction_action == -1);
    assert(arm_sky_pick_start());
    assert(arm_sky_pick_run() == ARM_SKY_LOWERING && !flip_action && suction_action == 1);
    arm_sky_suction_set(false);
    assert(arm_sky_pick_run() == ARM_SKY_OPENING && suction_action == -1);
}

static void Check_Arm_Sequence(void)
{
    const unsigned int previous_lift_calls = first_lift_calls;
    assert(arm_box_pick_start());
    box_angle = -1.2f;
    assert(arm_box_run() == ARM_BOX_CLOSING && ground_claw_action == 1);
    box_angle = -1.49f;
    assert(arm_box_run() == ARM_BOX_CLOSING);
    box_angle = -1.5f;
    assert(arm_box_run() == ARM_BOX_OPEN_EMPTY && ground_claw_action == -1);
    assert(arm_box_run() == ARM_BOX_OPEN_EMPTY && first_lift_calls == previous_lift_calls);
    assert(arm_box_pick_start());
    box_angle = GROUND_ZERO;
    for (unsigned int i = 0U; i < 10U; i++)
    {
        box_rx_ms += 10U;
        assert(arm_box_run() == ARM_BOX_CLOSING);
    }
    box_angle = -1.183f;
    box_rx_ms += 10U;
    assert(arm_box_run() == ARM_BOX_CLOSING);
    for (unsigned int i = 0U; i < 10U; i++)
    {
        assert(arm_box_run() == ARM_BOX_CLOSING);
    }
    for (unsigned int i = 0U; i < 6U; i++)
    {
        box_rx_ms += 10U;
        assert(arm_box_run() == ARM_BOX_CLOSING);
    }
    assert(first_lift_calls == previous_lift_calls);
    box_rx_ms += 10U;
    assert(arm_box_run_with_lift_ready(false) == ARM_BOX_WAIT_LIFT);
    assert(first_lift_calls == previous_lift_calls && ground_claw_action == 1);
    assert(arm_box_run_with_lift_target(true, 2.0f) == ARM_BOX_LIFTING && first_lift_target == 2.0f);
    assert(arm_box_place_start_at(2.4f));
    assert(arm_box_run() == ARM_BOX_LOWERING && ground_claw_action == 1);
    assert(first_lift_target == 2.4f);
    assert(arm_box_run() == ARM_BOX_LOWERING && ground_claw_action == 1);
    first_lift_arrived = true;
    assert(arm_box_run() == ARM_BOX_OPEN_PLACED && ground_claw_action == -1);
    assert(first_lift_target == 2.4f);

    flip_action = false;
    arm_sky_suction_run(true, false);
    assert(suction_action == 1 && !flip_action);
    arm_sky_suction_run(true, true);
    assert(flip_action);
    arm_sky_suction_run(false, false);
    assert(suction_action == -1);
}

static void Check_Ground_Deploy_Button(void)
{
    uart_rx(NULL, 0U);
    remote_arm_init();
    first_lift_arrived                = false;
    first_lift_at_zero                = true;
    box_angle                         = 0.0f;
    const unsigned int previous_lifts = lift_calls;

    /* 带着高档切入不触发，重新拨高才开始抬升。 */
    Run_Mode(172U, 172U, 992U, 1811U, 992U, 1811U);
    assert(ground_claw_action == 0);
    Run_Mode(1811U, 172U, 1811U, 172U, 992U, 172U);
    assert(ground_claw_action == 0);
    Run_Mode(172U, 172U, 992U, 1811U, 992U, 1811U);
    assert(ground_claw_action == 0 && first_lift_target == LIFT1_MID_RAD);
    first_lift_at_zero = false;
    first_lift_arrived = true;
    Run_Mode(172U, 172U, 992U, 1811U, 992U, 1811U);
    assert(ground_claw_action == -1 && first_lift_target == LIFT1_MID_RAD);

    /* 展开途中即使触发张开过扭保护，也允许反向收爪。 */
    box_angle         = 0.5f;
    ground_grip_state = GROUND_GRIP_OPEN_FAULT;
    Run_Mode(172U, 172U, 992U, 172U, 992U, 172U);
    Run_Mode(172U, 172U, 992U, 1811U, 992U, 1811U);
    assert(ground_claw_action == 1 && first_lift_target == LIFT1_MID_RAD);
    box_angle = 0.1f;
    Run_Mode(172U, 172U, 992U, 1811U, 992U, 1811U);
    assert(ground_claw_action == 1 && first_lift_target == LIFT1_MID_RAD);
    box_angle = 0.0f;
    Run_Mode(172U, 172U, 992U, 1811U, 992U, 1811U);
    assert(ground_claw_action == 1 && first_lift_target == LIFT1_LOW_RAD);
    assert(lift_calls == previous_lifts);
}

int main(void)
{
    Check_Wheel_Limits();
    assert(REMOTE_CAN == BSP_CAN_BUS_1);
    assert(DJI_Motor_InitBus(REMOTE_CAN) == BSP_CAN_OK);
    remote_init();
    assert(receive_starts == 1U && send_calls == 0U);
    assert(sky_inits == 1U && ground_inits == 1U && lift_inits == 1U);
    Run_Remote_Cycle();
    assert(sky_claw_action == 0 && sky_grip_inits == 0U && sky_zero_calls == 0U);
    assert(dm_action == 0 && ground_claw_action == 0 && suction_action == 0);
    assert(lift_calls == 0U && first_lift_calls == 0U);
    assert(sky_standby_calls == 1U && ground_standby_calls == 1U && lift_standby_calls == 1U);
    Check_Mode_Controls();
    Check_Lift_Controls();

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
    Run_Remote_Cycle();
    assert(test_irq_mask == 1U);
    test_irq_mask = 0U;
    assert(receive_starts == 1U);
    uart_rx(NULL, 0U);
    assert(!RC_HasFrame());
    error_during_start = true;
    Run_Remote_Cycle();
    assert(receive_starts == 2U);
    error_during_start = false;
    Run_Remote_Cycle();
    assert(receive_starts == 3U && !RC_HasFrame());

    if (REMOTE_LF_ID == 0U && REMOTE_RF_ID == 0U && REMOTE_RB_ID == 0U && REMOTE_LB_ID == 0U)
    {
        assert(send_calls == 0U);
        /* 一级使能失败时，已初始化的二级仍能响应 CH10。 */
        unsigned int previous_first = first_lift_calls;
        unsigned int previous_calls = lift_calls;
        lift_status                 = BSP_CAN_BUSY;
        remote_init();
        Run_Mode(172U, 992U, 992U, 172U, 992U, 992U);
        assert(lift_calls == previous_calls + 1U);
        Run_Mode(172U, 992U, 992U, 172U, 992U, 172U);
        assert(first_lift_calls == previous_first + 2U);
        assert(lift_calls == previous_calls + 2U && lift_level == LIFT2_LEVEL_1);
        assert(lift_target == 0);
        uart_rx(NULL, 0U);
        Check_Sky_Only();
        Check_Arm_Only();
        Check_Shared_Lifts();
        Check_Arm_Sequence();
        Check_Ground_Deploy_Button();
        Check_Sky_Pickup();
        puts("Remote channel mapping and unconfigured wheel checks passed");
        return 0;
    }

    /* 无反馈时只发送零输出，不能直接按摇杆目标启动。 */
    assert(send_calls > 0U);
    const int16_t stopped[] = { 0, 0, 0, 0 };
    Check_Motors(stopped);

    const uint8_t ids[] = { REMOTE_LF_ID, REMOTE_RF_ID, REMOTE_RB_ID, REMOTE_LB_ID };
    for (unsigned int index = 0U; index < 4U; index++)
    {
        Feed_Motor(ids[index], 0);
    }
    /* 两种四轮配置各占一个控制 ID，每周期只发一帧。 */
    const unsigned int before = send_calls;
    Run_Channels(800, 700, 500, -300);
    assert(send_calls == before + 1U);
    const int16_t combined[] = { 200, -800, 200, -800 };
    Check_Motors(combined);

    Run_Channels(0, 0, 0, 0);
    Run_Channels(0, 0, 0, 0);  // 零反馈下等速度环微分项消退
    Check_Motors(stopped);

    /* 回中目标为零，电机仍有转速时，速度环输出制动力。 */
    Feed_Motor(REMOTE_LF_ID, 100);
    Run_Channels(0, 0, 0, 0);
    DJI_Motor_t *const motors[] = {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    assert(motors[REMOTE_LF_ID - 1U]->target_speed == 0);
    assert(motors[REMOTE_LF_ID - 1U]->current_out < 0);
    Check_Sky_Only();
    Check_Arm_Only();
    Check_Shared_Lifts();
    puts("Remote mecanum and CAN routing checks passed");
}
