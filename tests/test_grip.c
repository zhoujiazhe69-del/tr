#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "Arm_control.h"
#include "arm_dm.h"
#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "lift.h"

enum
{
    COMMAND_STOP,
    COMMAND_MODE,
    COMMAND_OVERCURRENT,
    COMMAND_MIT,
    COMMAND_QUERY,
    COMMAND_START
};

static unsigned int dm_calls;
static unsigned int dji_calls;
static unsigned int modes;
static unsigned int delays;
static unsigned int registrations;
static uint32_t tick_ms;
uint32_t test_irq_mask;
static BSP_CAN_Frame_t dji_frame;
static int dm_log[96];
static float dm_angle;
static float dm_speed;
static float dm_kp;
static float dm_kd;
static float dm_torque;
static const DM_MIT_Config_t dm4310_range = { 12.5f, 30.0f, 10.0f };
static bool received;
static DM_Motor_msg feedback;
static BSP_CAN_Status_e dm_status = BSP_CAN_OK;
static BSP_CAN_RxCallback_t callbacks[BSP_CAN_BUS_COUNT];

void BSP_DelayMs(uint32_t ms)
{
    assert(ms == 5U);
    delays++;
}

uint32_t BSP_GetTickMs(void)
{
    return tick_ms;
}

static BSP_CAN_Status_e Record_DM(BSP_CAN_Bus_e bus, uint32_t id, int command)
{
    assert((bus == GROUND_CAN && id == GROUND_ID) ||
           (bus == SKY_ARM_DM_CAN && id == SKY_ARM_DM_ID));
    assert(dm_calls < sizeof(dm_log) / sizeof(dm_log[0]));
    dm_log[dm_calls++] = command;
    return dm_status;
}

BSP_CAN_Status_e DM_Stop(BSP_CAN_Bus_e bus, uint8_t mode, uint32_t id)
{
    assert(mode == DM_Mode_MIT);
    return Record_DM(bus, id, COMMAND_STOP);
}

BSP_CAN_Status_e DM_Set_Mode(BSP_CAN_Bus_e bus, uint32_t id, uint8_t mode)
{
    assert(mode == DM_Mode_MIT);
    if (dm_status == BSP_CAN_OK)
    {
        modes++;
    }
    return Record_DM(bus, id, COMMAND_MODE);
}

BSP_CAN_Status_e DM_Start(BSP_CAN_Bus_e bus, uint8_t mode, uint32_t id)
{
    assert(mode == DM_Mode_MIT);
    return Record_DM(bus, id, COMMAND_START);
}

const DM_MIT_Config_t *DM_Motor_Get_Config(uint32_t id)
{
    static const DM_MIT_Config_t ground_range = { 12.5f, 10.0f, 28.0f };
    if (id == GROUND_ID)
    {
        return &ground_range;
    }
    assert(id == DM4310_ID);
    return &dm4310_range;
}

BSP_CAN_Status_e DM_Motor_Set_Config(BSP_CAN_Bus_e bus, uint32_t id, const DM_MIT_Config_t *config)
{
    assert((bus == SKY_ARM_DM_CAN && id == SKY_ARM_DM_ID && config == &dm4310_range) ||
           (bus == GROUND_CAN && id == GROUND_ID && config == NULL));
    return BSP_CAN_OK;
}

BSP_CAN_Status_e CAN_Motor_DM_Read_Reg(BSP_CAN_Bus_e bus, uint32_t id, uint8_t rid)
{
    assert(rid == DM_REG_MST_ID);
    return Record_DM(bus, id, COMMAND_QUERY);
}

BSP_CAN_Status_e CAN_Motor_DM_MIT(BSP_CAN_Bus_e bus, uint32_t id, float angle, float speed,
                                  float kp, float kd, float torque)
{
    if (id == GROUND_ID)
    {
        assert(torque == 0.0f && fabsf(speed) <= BALL_CLOSE_SPEED_RAD_S);
        if (kp > 0.0f)
        {
            assert(kp == GROUND_KP && kd == GROUND_MIT_KD);
            assert(kp * fabsf(angle - feedback.position_rad) + kd * fabsf(speed - feedback.speed_rad_s) <= GROUND_CMD_LIMIT_NM + 0.0001f);
        }
        else
        {
            assert(angle == 0.0f && speed == 0.0f && kp == 0.0f && kd == 0.0f);
        }
    }
    dm_angle  = angle;
    dm_speed  = speed;
    dm_kp     = kp;
    dm_kd     = kd;
    dm_torque = torque;
    return Record_DM(bus, id, COMMAND_MIT);
}

BSP_CAN_Status_e CAN_Motor_DM_Write_Reg(BSP_CAN_Bus_e bus, uint32_t id, uint8_t rid, uint32_t value)
{
    float threshold;
    memcpy(&threshold, &value, sizeof(threshold));
    assert(bus == SKY_ARM_DM_CAN && rid == DM_REG_OC_VALUE && threshold == SKY_ARM_DM_OC_RATIO);
    return Record_DM(bus, id, COMMAND_OVERCURRENT);
}

bool DM_Motor_Get_Feedback(BSP_CAN_Bus_e bus, uint32_t id, DM_Motor_msg *data)
{
    assert((bus == GROUND_CAN && id == GROUND_ID) ||
           (bus == SKY_ARM_DM_CAN && id == SKY_ARM_DM_ID) ||
           (bus == LIFT1_CAN && id == LIFT1_ID));
    assert(data != NULL);
    *data = feedback;
    return received;
}

BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    assert((bus == SKY_CAN || bus == SKY_ARM_M3508_CAN) && frame != NULL && frame->length == 8U);
    dji_frame = *frame;
    dji_calls++;
    return BSP_CAN_OK;
}

BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e bus, BSP_CAN_RxCallback_t callback)
{
    assert((unsigned int)bus < BSP_CAN_BUS_COUNT);
    callbacks[bus] = callback;
    registrations++;
    return BSP_CAN_OK;
}

static void Feed_Sky(uint16_t ecd, int16_t speed, int16_t current)
{
    BSP_CAN_Frame_t frame = { .id = 0x200U + SKY_ID, .length = 8U };
    frame.data[0]         = (uint8_t)(ecd >> 8);
    frame.data[1]         = (uint8_t)ecd;
    frame.data[2]         = (uint8_t)((uint16_t)speed >> 8);
    frame.data[3]         = (uint8_t)speed;
    frame.data[4]         = (uint8_t)((uint16_t)current >> 8);
    frame.data[5]         = (uint8_t)current;
    callbacks[SKY_CAN](SKY_CAN, &frame);
}

static void Confirm_Sky_Zero(uint16_t ecd, uint16_t zero_ecd)
{
    for (uint32_t elapsed = 0U; elapsed < 100U; elapsed++)
    {
        Feed_Sky(ecd, 0, SKY_ZERO_CURRENT_MA + 1);
        assert(!sky_grip_confirm_zero() && sky_grip_state == SKY_GRIP_OPENING);
        tick_ms++;
    }
    Feed_Sky(zero_ecd, 0, SKY_ZERO_CURRENT_MA + 1);
    assert(sky_grip_confirm_zero() && sky_grip_state == SKY_GRIP_HOME_HOLD);
}

static void Confirm_Sky_Hold(uint16_t ecd, uint16_t held_ecd)
{
    for (uint32_t elapsed = 0U; elapsed < SKY_CLOSE_STILL_MS; elapsed++)
    {
        Feed_Sky(ecd, 0, 0);
        sky_grip(0.5f);
        assert(sky_grip_state == SKY_GRIP_HOMING);
        tick_ms++;
    }
    Feed_Sky(held_ecd, 0, 0);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOLDING);
}

static void test_sky_grip(void)
{
    DJI_Motor_t *const motors[] = {
        &motor_2006.ID1, &motor_2006.ID2, &motor_2006.ID3, &motor_2006.ID4,
        &motor_2006.ID5, &motor_2006.ID6, &motor_2006.ID7, &motor_2006.ID8
    };
    const uint32_t id = SKY_ID;
    sky_grip(0.5f);
    assert(dji_calls == 0U);
    sky_grip_init();
    assert(registrations == 1U && callbacks[BSP_CAN_BUS_2] == NULL);
    if (id == 0U)
    {
        sky_grip(0.5f);
        sky_release();
        assert(dji_calls == 0U);
        return;
    }

    assert(id >= 1U && id <= 8U);
    DJI_Motor_t *motor = motors[id - 1U];
    assert(motor->first_receive == 0U && dji_calls == 1U);
    assert(sky_grip_state == SKY_GRIP_IDLE && motor->current_out == 0);
    tick_ms += 10000U;
    sky_grip(0.5f);
    assert(motor->first_receive == 0U && dji_calls == 2U);
    assert(sky_grip_state == SKY_GRIP_OPENING && motor->target_speed == 1260 && motor->current_out > 0);

    /* 张开电流超过阈值时定零，夹取时跨过编码器回绕。 */
    const uint16_t start   = 100U;
    const uint16_t contact = 8142U;
    const uint32_t slot    = (id - 1U) % 4U;
    Feed_Sky(start - 10U, 0, -(SKY_ZERO_CURRENT_MA + 1));
    assert(!sky_grip_confirm_zero());
    Feed_Sky(start - 5U, 0, SKY_ZERO_CURRENT_MA);
    test_irq_mask = 1U;
    assert(!sky_grip_confirm_zero());
    assert(test_irq_mask == 1U);
    test_irq_mask = 0U;
    Feed_Sky(start - 5U, 0, SKY_ZERO_CURRENT_MA + 1);
    assert(!sky_grip_confirm_zero());
    tick_ms += 50U;
    Feed_Sky(start - 5U, 0, SKY_ZERO_CURRENT_MA + 1);
    assert(!sky_grip_confirm_zero());
    tick_ms += 49U;
    Feed_Sky(start - 5U, 0, SKY_ZERO_CURRENT_MA);
    assert(!sky_grip_confirm_zero());
    tick_ms++;
    Confirm_Sky_Zero(start - 1U, start);
    assert(sky_grip_state == SKY_GRIP_HOME_HOLD && motor->target_speed == 0 && motor->current_out == 0);

    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOMING && motor->target_speed == -171);
    assert(motor->current_out < 0 && motor->current_out > -SKY_ZERO_CURRENT_MA);
    sky_grip(100.0f);
    assert(motor->target_speed == -1260);

    /* 夹取范围内持续移动时，即使电流超过原阈值也不能确认。 */
    for (uint32_t elapsed = 0U; elapsed <= SKY_CLOSE_STILL_MS; elapsed++)
    {
        Feed_Sky((uint16_t)(contact - elapsed), 0, SKY_ZERO_CURRENT_MA + 1);
        sky_grip(0.5f);
        assert(sky_grip_state == SKY_GRIP_HOMING);
        tick_ms++;
    }

    const uint16_t held = contact - SKY_CLOSE_STILL_MS - SKY_CLOSE_STILL_ECD - 1U;
    Feed_Sky(held, 0, 0);
    assert(!sky_home());
    tick_ms += SKY_CLOSE_STILL_MS;
    Feed_Sky(held, 0, 0);
    assert(!sky_home());
    Confirm_Sky_Hold(held + 1U, held);
    assert(motor->target_speed == -171 && motor->current_out == -(int16_t)SKY_HOLD_LIMIT_MA);
    Feed_Sky(held - 5U, 0, 0);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOLDING && motor->current_out == -(int16_t)SKY_HOLD_LIMIT_MA);

    /* 第二次初始化以新挡块位置为零点，旧位置反馈不能触发定零。 */
    Feed_Sky(contact, 0, SKY_ZERO_CURRENT_MA + 1);
    sky_grip_init();
    assert(!sky_grip_confirm_zero() && motor->target_speed == 1260);
    assert(!sky_grip_confirm_zero());
    const uint16_t new_zero = start + 10U;
    Feed_Sky(new_zero - 1U, 0, SKY_ZERO_CURRENT_MA + 1);
    assert(!sky_grip_confirm_zero());
    tick_ms += 100U;
    assert(!sky_grip_confirm_zero());
    Confirm_Sky_Zero(new_zero - 1U, new_zero);
    assert(motor->current_out == 0);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOMING);

    /* 零位附近停稳或反馈超时，均不能完成确认。 */
    for (uint32_t elapsed = 0U; elapsed <= 300U; elapsed++)
    {
        Feed_Sky(new_zero + 1U, 0, SKY_ZERO_CURRENT_MA + 1);
        sky_grip(0.5f);
        assert(sky_grip_state == SKY_GRIP_HOMING);
        tick_ms++;
    }
    Feed_Sky(new_zero, 0, SKY_ZERO_CURRENT_MA + 1);
    sky_grip(0.5f);
    tick_ms += 10000U;
    unsigned int seek_calls = dji_calls;
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOMING && dji_calls == seek_calls + 1U && motor->current_out < 0);
    sky_grip(0.0f);
    assert(sky_grip_state == SKY_GRIP_IDLE && motor->current_out == 0);

    int32_t start_ecd = motor->total_ecd;
    uint16_t ecd      = new_zero;
    int32_t remaining = SKY_HOME_MAX_TRAVEL_ECD - 1;
    while (remaining >= 2048)
    {
        ecd = (uint16_t)((ecd + 6144U) % 8192U);
        Feed_Sky(ecd, -360, 0);
        sky_grip(100.0f);
        assert(sky_grip_state == SKY_GRIP_HOMING);
        remaining -= 2048;
    }
    ecd = (uint16_t)((ecd + 8192U - (uint32_t)remaining) % 8192U);
    Feed_Sky(ecd, -360, -(SKY_ZERO_CURRENT_MA + 1));
    assert(start_ecd - motor->total_ecd == 1862743);
    sky_grip(100.0f);
    assert(sky_grip_state == SKY_GRIP_HOMING);

    tick_ms += 300U;
    ecd = (uint16_t)((ecd + 8191U) % 8192U);
    Feed_Sky(ecd, -360, -(SKY_ZERO_CURRENT_MA + 1));
    sky_grip(100.0f);
    assert(sky_grip_state == SKY_GRIP_HOME_FAULT && motor->target_speed == 0 && motor->current_out == 0);
    assert(dji_frame.data[slot * 2U] == 0U && dji_frame.data[slot * 2U + 1U] == 0U);

    Feed_Sky(ecd, 0, -(SKY_ZERO_CURRENT_MA + 1));
    sky_grip(0.5f);
    sky_release();
    assert(sky_grip_state == SKY_GRIP_HOME_FAULT && motor->current_out == 0);

    sky_grip_init();
    assert(sky_grip_state == SKY_GRIP_IDLE && motor->current_out == 0);
    assert(!sky_grip_confirm_zero());
    tick_ms = UINT32_MAX - 50U;
    Confirm_Sky_Zero(ecd, ecd);
    tick_ms               = UINT32_MAX - 150U;
    const uint16_t closed = (uint16_t)((ecd + 8192U - (SKY_CLOSE_STILL_ECD + 5U)) % 8192U);
    Confirm_Sky_Hold(closed, closed);
    ecd = closed;
    assert(motor->current_out == -(int16_t)SKY_HOLD_LIMIT_MA && dm_calls == 0U);

    /* 物块滑脱后即使仍在持续夹紧，碰到原行程上限也必须停电流。 */
    motor->total_ecd -= SKY_HOME_MAX_TRAVEL_ECD - 1 - (SKY_CLOSE_STILL_ECD + 5);
    Feed_Sky(ecd, 0, 0);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOLDING && motor->current_out < 0);
    ecd = (uint16_t)((ecd + 8191U) % 8192U);
    Feed_Sky(ecd, 0, 0);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOME_FAULT && motor->target_speed == 0 && motor->current_out == 0);

    sky_grip_init();
    sky_grip(0.0f);
    sky_release();
    assert(sky_grip_state == SKY_GRIP_OPENING && motor->target_speed == 1260);
}

static void test_ground_grip(void)
{
    dm_calls  = 0U;
    modes     = 0U;
    delays    = 0U;
    dm_status = BSP_CAN_BUSY;
    assert(ground_init() == BSP_CAN_BUSY && dm_calls == 1U && delays == 0U);
    dm_status = BSP_CAN_OK;
    dm_calls  = 0U;
    assert(ground_init() == BSP_CAN_OK);
    assert(dm_calls == 4U && delays == 3U && modes == 1U);
    assert(dm_log[0] == COMMAND_STOP && dm_log[1] == COMMAND_MODE);
    assert(dm_log[2] == COMMAND_MIT && dm_log[3] == COMMAND_START && dm_speed == 0.0f);

    assert(dm_kd == 0.0f && GROUND_MAX_SPEED == 3.0f);
    assert(GROUND_KP == 100.0f && GROUND_MIT_KD == 5.0f);
    assert(GROUND_CMD_LIMIT_NM == 6.0f && GROUND_TRIP_NM == 6.5f);
    assert(GROUND_TRIP_CONFIRM_MS == 200U);
    const float closed = (GROUND_DIR > 0) ? GROUND_MAX : GROUND_MIN;
#ifndef GRIP_TEST_CONFIG_H
    assert(GROUND_ZERO == 1.35f && closed == -1.2f);
#endif
    unsigned int sky_calls = dji_calls;
    received               = false;
    ground_grip(0.3f);
    assert(dm_calls == 5U && dm_log[4] == COMMAND_MIT && dm_speed == 0.0f);
    assert(dm_kd == 0.0f);
    received = true;
    feedback = (DM_Motor_msg){ .ERR = 1U, .rx_ms = tick_ms, .position_rad = GROUND_ZERO };
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_OPENING && dm_speed == 0.0f);
    assert(dm_angle == GROUND_ZERO && dm_kp == GROUND_KP && dm_kd == GROUND_MIT_KD);
    ground_grip(0.3f);
    assert(ground_grip_state == GROUND_GRIP_APPROACH);
    assert(dm_speed == 0.3f * GROUND_DIR);

    /* 静止时限制速度误差，跟随时以 3 rad/s 推进位置。 */
    tick_ms += 2U;
    feedback.rx_ms     = tick_ms;
    feedback.torque_nm = 4.0f;
    ground_grip(100.0f);
    assert(dm_speed * GROUND_DIR > 0.0f && fabsf(dm_speed) < GROUND_MAX_SPEED);
    const float estimate = dm_kp * fabsf(dm_angle - GROUND_ZERO) + dm_kd * fabsf(dm_speed);
    assert(estimate > 5.9f && estimate <= GROUND_CMD_LIMIT_NM);
    feedback.position_rad = dm_angle;
    feedback.speed_rad_s  = GROUND_MAX_SPEED * GROUND_DIR;
    tick_ms += 2U;
    feedback.rx_ms = tick_ms;
    ground_grip(100.0f);
    assert(dm_speed == 3.0f * GROUND_DIR && fabsf(dm_angle - feedback.position_rad - 0.006f * GROUND_DIR) < 0.00001f);
    feedback.speed_rad_s  = 0.0f;
    feedback.position_rad = closed;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_HOLDING && dm_angle == closed && dm_speed == 0.0f);
    ground_grip(GROUND_MAX_SPEED);
    assert(dm_angle == closed && dm_speed == 0.0f && dm_kp == GROUND_KP);

    /* 反向动作从当前反馈出发，回到张开端后保持位置。 */
    ground_grip(-0.3f);
    assert(ground_grip_state == GROUND_GRIP_OPENING && dm_speed * GROUND_DIR < 0.0f);
    tick_ms += 2U;
    feedback.rx_ms       = tick_ms;
    feedback.speed_rad_s = -GROUND_MAX_SPEED * GROUND_DIR;
    ground_release();
    assert(dm_speed == -3.0f * GROUND_DIR && fabsf(dm_angle - closed + 0.006f * GROUND_DIR) < 0.00001f);
    feedback.position_rad = GROUND_ZERO;
    feedback.speed_rad_s  = 0.0f;
    ground_release();
    assert(dm_angle == GROUND_ZERO && dm_speed == 0.0f && dm_kp == GROUND_KP);

    const float mid           = (GROUND_MIN + GROUND_MAX) * 0.5f;
    const float custom_target = mid + 0.1f * GROUND_DIR;
    feedback.position_rad     = mid;
    ground_grip_to(0.3f, custom_target);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_speed == 0.3f * GROUND_DIR);
    feedback.position_rad = custom_target;
    ground_grip_to(0.3f, custom_target);
    assert(ground_grip_state == GROUND_GRIP_HOLDING && dm_angle == custom_target && dm_speed == 0.0f);
    feedback.position_rad = closed;
    ground_grip_to(0.3f, closed + 0.5f * GROUND_DIR);
    assert(dm_angle == closed && dm_speed == 0.0f);
    feedback.torque_nm = 0.0f;

    ground_grip(0.0f);
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_STARTING && dm_log[dm_calls - 1U] == COMMAND_START);
    feedback.position_rad = GROUND_ZERO;
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_OPENING && dm_log[dm_calls - 1U] == COMMAND_MIT);
    assert(dm_speed == 0.0f);

    ground_grip(0.0f);
    assert(ground_grip_state == GROUND_GRIP_IDLE && dm_log[dm_calls - 1U] == COMMAND_STOP);
    feedback.position_rad = GROUND_ZERO - 0.5f * GROUND_DIR;
    ground_grip(0.3f);
    assert(ground_grip_state == GROUND_GRIP_STARTING && dm_log[dm_calls - 1U] == COMMAND_START);
    ground_grip(0.3f);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_speed == 0.3f * GROUND_DIR);

    /* 起步峰值回落后重新计时，持续超限满 200 ms 才锁定。 */
    feedback.torque_nm = -GROUND_TRIP_NM - 0.1f;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kp == GROUND_KP);
    tick_ms += 10U;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kp == GROUND_KP);
    feedback.rx_ms     = ++tick_ms;
    feedback.torque_nm = -GROUND_TRIP_NM;
    ground_grip(GROUND_MAX_SPEED);
    feedback.rx_ms     = ++tick_ms;
    feedback.torque_nm = -GROUND_TRIP_NM - 0.1f;
    ground_grip(GROUND_MAX_SPEED);
    for (uint32_t elapsed = 10U; elapsed < GROUND_TRIP_CONFIRM_MS; elapsed += 10U)
    {
        tick_ms += 10U;
        feedback.rx_ms = tick_ms;
        ground_grip(GROUND_MAX_SPEED);
        assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kp == GROUND_KP);
    }
    tick_ms += 9U;
    feedback.rx_ms = tick_ms;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kp == GROUND_KP);
    tick_ms++;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kp == GROUND_KP);
    feedback.rx_ms = tick_ms;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_CLOSE_FAULT && dm_speed == 0.0f && dm_kd == 0.0f);
    feedback.torque_nm = 0.0f;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_CLOSE_FAULT && dm_kd == 0.0f);
    feedback.position_rad = mid;
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_OPENING && dm_speed * GROUND_DIR < 0.0f && dm_kp == GROUND_KP);
    tick_ms += GROUND_FEEDBACK_MS;
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_STARTING && dm_speed == 0.0f && dm_kd == 0.0f);
    feedback.rx_ms = tick_ms;
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_OPENING && dm_kd == GROUND_MIT_KD);
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kd == GROUND_MIT_KD);
    feedback.ERR = 8U;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_STARTING && dm_kd == 0.0f);
    feedback.ERR = 1U;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kd == GROUND_MIT_KD);
    ground_grip(0.0f);
    ground_grip(GROUND_MAX_SPEED);
    assert(dm_log[dm_calls - 2U] == COMMAND_MIT && dm_speed == 0.0f && dm_kd == 0.0f);
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kd == GROUND_MIT_KD);
    feedback.speed_rad_s = NAN;
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_STARTING && dm_speed == 0.0f && dm_kd == 0.0f);
    feedback.speed_rad_s = 0.0f;
    assert(ground_dm_pause() == BSP_CAN_OK && dm_kd == 0.0f && ground_grip_state == GROUND_GRIP_IDLE);
    ground_grip(GROUND_MAX_SPEED);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kd == GROUND_MIT_KD);
    assert(modes == 1U && delays == 3U && dji_calls == sky_calls);
}

static void test_ball_grip(void)
{
    dm_calls = 0U;
    ground_grip(0.0f);
    assert(dm_calls == 1U && dm_log[0] == COMMAND_STOP);
#ifndef TEST_BALL_INVALID
#ifdef TEST_BALL_DEFAULTS
    assert(BALL_OPEN_RAD == 1.35f && BALL_GRIP_RAD == -7.5f);
#endif
    assert(BALL_CLOSE_SPEED_RAD_S == 6.0f);
    assert(BALL_TRIP_NM == 5.0f && BALL_TRIP_CONFIRM_MS == 100U);
    received = true;
    feedback = (DM_Motor_msg){ .ERR = 1U, .rx_ms = tick_ms, .position_rad = BALL_OPEN_RAD };
    assert(ball_grip(true));
    assert(dm_calls == 3U && dm_log[2] == COMMAND_START);
    assert(ball_grip(true) && ground_grip_state == GROUND_GRIP_APPROACH);
    assert(!ground_grip_holding());
    const float close_direction = copysignf(1.0f, BALL_GRIP_RAD - BALL_OPEN_RAD);
    feedback.speed_rad_s        = BALL_CLOSE_SPEED_RAD_S * close_direction;
    tick_ms += 2U;
    feedback.rx_ms = tick_ms;
    assert(ball_grip(true) && dm_speed == BALL_CLOSE_SPEED_RAD_S * close_direction);
    assert(fabsf(dm_angle - BALL_OPEN_RAD - 0.012f * close_direction) < 0.00001f);
    feedback.position_rad = BALL_GRIP_RAD;
    feedback.speed_rad_s  = 0.0f;
    assert(ball_grip(true) && dm_angle == BALL_GRIP_RAD && dm_speed == 0.0f);
    assert(ground_grip_state == GROUND_GRIP_HOLDING);
    assert(ground_grip_holding());
    tick_ms += GROUND_FEEDBACK_MS;
    assert(!ground_grip_holding());
    feedback.rx_ms = tick_ms;
    assert(ball_grip(false) && ground_grip_state == GROUND_GRIP_OPENING);
    feedback.speed_rad_s = -GROUND_MAX_SPEED * close_direction;
    tick_ms += 2U;
    feedback.rx_ms = tick_ms;
    assert(ball_grip(false) && dm_speed == -GROUND_MAX_SPEED * close_direction);
    feedback.position_rad = BALL_OPEN_RAD;
    feedback.speed_rad_s  = 0.0f;
    assert(ball_grip(false) && dm_angle == BALL_OPEN_RAD && dm_speed == 0.0f);
    feedback.torque_nm = BALL_TRIP_NM + 0.1f;
    assert(ball_grip(true) && ground_grip_state == GROUND_GRIP_APPROACH);
    for (unsigned int i = 0U; i < 9U; i++)
    {
        tick_ms += 10U;
        feedback.rx_ms = tick_ms;
        assert(ball_grip(true) && ground_grip_state == GROUND_GRIP_APPROACH);
    }
    tick_ms += GROUND_FEEDBACK_MS;
    assert(ball_grip(true) && ground_grip_state == GROUND_GRIP_STARTING && dm_kp == 0.0f);
    feedback.rx_ms = tick_ms;
    assert(ball_grip(true) && ground_grip_state == GROUND_GRIP_APPROACH);
    for (unsigned int i = 0U; i < 9U; i++)
    {
        tick_ms += 10U;
        feedback.rx_ms = tick_ms;
        assert(ball_grip(true) && ground_grip_state == GROUND_GRIP_APPROACH);
    }
    tick_ms += 10U;
    feedback.rx_ms = tick_ms;
    assert(ball_grip(true) && ground_grip_state == GROUND_GRIP_CLOSE_FAULT);
    assert(dm_kp == 0.0f && dm_kd == 0.0f && dm_torque == 0.0f);
    assert(ground_dm_pause() == BSP_CAN_OK && ground_grip_state == GROUND_GRIP_IDLE);
    feedback.torque_nm    = 0.0f;
    feedback.position_rad = GROUND_ZERO;
    ground_grip(0.3f);
    assert(dm_kp == GROUND_KP && dm_speed == 0.3f * GROUND_DIR);
#else
    assert(!ball_grip(true) && !ball_grip(false));
    assert(dm_calls == 1U && ground_grip_state == GROUND_GRIP_IDLE);
#endif
}

static void Test_Sky_Arm(void)
{
    const float horizontal = 0.0f;
    const float upright    = 1.5707963f;
    unsigned int start_dm  = dm_calls;
    received               = false;
    sky_init();
    unsigned int start_dji = dji_calls;
    unsigned int init_dm   = dm_calls;
    if (SKY_ARM_DM_ID == 0U)
    {
        dm_turnback();
        dm_trun();
        assert(!dm_init_angle() && dm_calls == start_dm);
    }
    else
    {
        assert(init_dm == start_dm + 5U);
        assert(dm_log[start_dm] == COMMAND_STOP && dm_log[start_dm + 1U] == COMMAND_MODE);
        assert(dm_log[start_dm + 2U] == COMMAND_OVERCURRENT);
        assert(dm_log[start_dm + 3U] == COMMAND_MIT && dm_log[start_dm + 4U] == COMMAND_START);
        assert(dm_angle == 0.0f && dm_speed == 0.0f && dm_kp == 0.0f && dm_kd == 0.0f && dm_torque == 0.0f);
        assert(!dm_init_angle() && dm_calls == init_dm);
        dm_turnback();
        dm_trun();
        assert(dm_calls == init_dm + 2U && dm_kp == 0.0f && dm_torque == 0.0f);

        received              = true;
        feedback.ERR          = 1U;
        feedback.rx_ms        = tick_ms;
        feedback.position_rad = horizontal;
        sky_dm_hold_position();
        assert(dm_init_angle() && dm_angle == horizontal && dm_speed == 0.0f);
        assert(dm_kp == SKY_ARM_DM_MIT_KP && dm_kd == SKY_ARM_DM_MIT_KD);
        assert(fabsf(dm_torque - 1.49f) < 0.00001f);

        sky_dm_set_speed_limit(0.6f);
        dm_trun();
        assert(dm_angle == horizontal && dm_speed == 0.6f);
        assert(fabsf(dm_torque - 1.49f) < 0.00001f);
        tick_ms += 2U;
        dm_trun();
        assert(fabsf(dm_angle - 0.0012f) < 0.00001f);

        /* 从旧死区内重新发起转出，给定最终到达精确直立角。 */
        feedback.position_rad = upright - 0.04f;
        sky_dm_hold_position();
        dm_trun();
        assert(dm_angle == feedback.position_rad && dm_speed > 0.0f && dm_speed < 0.6f);
        tick_ms += 70U;
        feedback.rx_ms = tick_ms;
        dm_trun();
        assert(dm_angle == upright && dm_speed == 0.0f);
        feedback.position_rad = upright + 0.01f;
        dm_trun();
        assert(dm_angle == upright && dm_speed == 0.0f);
        assert(fabsf(dm_torque - 0.26f) < 0.00001f);

        dm_turnback();
        assert(dm_angle == feedback.position_rad && dm_speed == -0.6f);
        assert(fabsf(dm_torque - 0.26f) < 0.00001f);
        feedback.position_rad = upright / 2.0f;
        dm_turnback();
        assert(dm_speed == -0.6f);
        assert(fabsf(dm_torque - 1.1297413f) < 0.00001f);
        feedback.position_rad = horizontal + 0.02f;
        tick_ms += 100U;
        feedback.rx_ms = tick_ms;
        dm_turnback();
        tick_ms += 150U;
        feedback.rx_ms = tick_ms;
        dm_turnback();
        assert(dm_angle == horizontal && dm_speed == 0.0f);
        assert(fabsf(dm_torque - (0.26f + 1.23f * cosf(feedback.position_rad))) < 0.00001f);
        feedback.position_rad = horizontal;
        tick_ms += 100U;
        dm_turnback();
        assert(dm_log[dm_calls - 1U] == COMMAND_START);
        dm_turnback();
        assert(dm_angle == 0.0f && dm_speed == 0.0f && dm_kp == 0.0f && dm_kd == 0.0f && dm_torque == 0.0f);
    }

    sky_flip_run(1);
    if ((SKY_ARM_M3508_ID == 0U) || ((SKY_ARM_M3508_DIR + 0) == 0))
    {
        assert(dji_calls == start_dji);
        return;
    }
    const unsigned int id       = SKY_ARM_M3508_ID;
    DJI_Motor_t *const motors[] = {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    assert(id >= 1U && id <= 8U && id != SKY_ID);
    DJI_Motor_t *flip         = motors[id - 1U];
    const unsigned int offset = ((id - 1U) % 4U) * 2U;
    assert(dji_calls == start_dji + 1U && dji_frame.id == (id <= 4U ? 0x200U : 0x1FFU));
    assert(dji_frame.data[offset] == 0U && dji_frame.data[offset + 1U] == 0U);

    BSP_CAN_Frame_t frame = { .id = 0x200U + id, .length = 8U };
    callbacks[SKY_ARM_M3508_CAN](SKY_ARM_M3508_CAN, &frame);
    sky_flip_run(0);
    int32_t flip_target = 39328 * (SKY_ARM_M3508_DIR + 0);
    assert(flip->target_ecd == flip_target);
    assert(flip->angle_pid->max_out == 30.0f * SKY_ARM_M3508_RATIO);
    assert(flip->current_out * (SKY_ARM_M3508_DIR + 0) > 0);
    frame.data[1] = 60U;
    callbacks[SKY_ARM_M3508_CAN](SKY_ARM_M3508_CAN, &frame);
    sky_flip_run(0);
    assert(flip->total_ecd == 60 && flip->target_ecd == flip_target);

    /* 未到位再按也从上次目标累加，第五次可越过一整圈。 */
    for (int press = 2; press <= 5; press++)
    {
        sky_flip_run(1);
        assert(flip->target_ecd == press * flip_target);
        sky_flip_run(0);
        assert(flip->target_ecd == press * flip_target);
    }

    sky_flip_return();
    assert(flip->target_ecd == 0);
    sky_flip_run(0);
    assert(flip->target_ecd == 0);
    sky_flip_run(1);
    assert(flip->target_ecd == flip_target);
    sky_flip_run(-1);
    assert(flip->target_ecd == 0 && flip->current_out * (SKY_ARM_M3508_DIR + 0) < 0);
    sky_flip_run(-2);
    assert(flip->target_ecd == -2 * flip_target);

    /* 实机翻转和夹爪共用一帧，跨组测试则需要两帧。 */
    const unsigned int stop_frames = ((id - 1U) / 4U == (SKY_ID - 1U) / 4U) ? 1U : 2U;
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_OPENING);
    const unsigned int before_stop = dji_calls;
    DJI_Motor_BeginCycle();
    assert(sky_stop() == BSP_CAN_OK);
    assert(DJI_Motor_EndCycle() == BSP_CAN_OK && dji_calls == before_stop + stop_frames);
    assert(sky_grip_state == SKY_GRIP_IDLE && flip->current_out == 0);
    assert(dm_speed == 0.0f && dm_kp == 0.0f && dm_kd == 0.0f && dm_torque == 0.0f);
    assert(isnan(sky_dm_reference_rad()));
    feedback.rx_ms        = tick_ms;
    feedback.position_rad = 0.4f;
    sky_dm_hold_position();
    assert(dm_angle == feedback.position_rad && dm_speed == 0.0f);
}

static void test_dm_feedback_checks(void)
{
    const float tolerance_rad = 0.05f;
    const float closed_rad    = (GROUND_DIR > 0) ? GROUND_MAX : GROUND_MIN;
    const unsigned int before = dm_calls;

    received = false;
    assert(!sky_dm_at_target(true, tolerance_rad));
    assert(!first_lift_at_target(LIFT1_MID_RAD, tolerance_rad));
    assert(!grip_dm_at_target(closed_rad, tolerance_rad));
    assert(!grip_torque_exceeded(2.0f));

    received              = true;
    feedback              = (DM_Motor_msg){ .ERR = 1U, .rx_ms = tick_ms };
    feedback.position_rad = SKY_ARM_DM_UPRIGHT_RAD - 0.02f;
    assert(sky_dm_at_target(true, tolerance_rad) == (SKY_ARM_DM_ID != 0U));
    assert(!sky_dm_at_target(false, tolerance_rad));
    feedback.position_rad = SKY_ARM_DM_HORIZONTAL_RAD;
    assert(sky_dm_at_target(false, tolerance_rad) == (SKY_ARM_DM_ID != 0U));

    feedback.position_rad = LIFT1_ZERO + LIFT1_MID_RAD * LIFT1_DIR + 0.02f;
    assert(first_lift_at_target(LIFT1_MID_RAD, tolerance_rad) == (LIFT1_ID != 0U));
    assert(!first_lift_at_target(LIFT1_HIGH_RAD, tolerance_rad));
    tick_ms += ARM_DM_FEEDBACK_MS;
    assert(!first_lift_at_target(LIFT1_MID_RAD, tolerance_rad));

    feedback.rx_ms        = tick_ms;
    feedback.position_rad = closed_rad;
    assert(grip_dm_at_target(closed_rad, tolerance_rad));
    assert(!grip_dm_at_target(closed_rad, -tolerance_rad));
    assert(!grip_dm_at_target(NAN, tolerance_rad));
    feedback.position_rad = GROUND_ZERO;
    feedback.torque_nm    = -2.5f;
    assert(!grip_dm_at_target(closed_rad, tolerance_rad));
    assert(grip_torque_exceeded(2.0f) && !grip_torque_exceeded(2.5f));
    feedback.ERR = 0U;
    assert(!grip_torque_exceeded(2.0f));
    feedback.ERR          = 1U;
    feedback.position_rad = closed_rad;
    tick_ms += GROUND_FEEDBACK_MS;
    assert(!grip_dm_at_target(closed_rad, tolerance_rad) && !grip_torque_exceeded(2.0f));
    assert(dm_calls == before);
}

int main(void)
{
    assert(SKY_CAN == BSP_CAN_BUS_1 && SKY_ARM_M3508_CAN == BSP_CAN_BUS_1);
    assert(SKY_ARM_DM_CAN == BSP_CAN_BUS_2 && GROUND_CAN == BSP_CAN_BUS_2);
    assert(DJI_Motor_InitBus(SKY_CAN) == BSP_CAN_OK);
    test_sky_grip();
    assert(grip_torque_check(-2.0f, 1.0f));
    assert(!grip_torque_check(1.0f, 1.0f));
    assert(!grip_torque_check(100.0f, 0.0f));
    test_ground_grip();
    test_ball_grip();
    Test_Sky_Arm();
    test_dm_feedback_checks();
    puts("Gripper and sky arm checks passed");
    return 0;
}
