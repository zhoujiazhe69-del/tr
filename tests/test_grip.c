#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "Arm_control.h"
#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"

enum
{
    COMMAND_STOP,
    COMMAND_MODE,
    COMMAND_MIT,
    COMMAND_OVERCURRENT,
    COMMAND_POS_SPEED,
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
static int dm_log[64];
static float dm_angle;
static float dm_speed;
static float dm_kp;
static float dm_kd;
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
    assert(mode == ((bus == GROUND_CAN) ? DM_Mode_MIT : DM_Mode_Pos_Speed));
    return Record_DM(bus, id, COMMAND_STOP);
}

BSP_CAN_Status_e DM_Set_Mode(BSP_CAN_Bus_e bus, uint32_t id, uint8_t mode)
{
    assert(mode == ((bus == GROUND_CAN) ? DM_Mode_MIT : DM_Mode_Pos_Speed));
    modes++;
    return Record_DM(bus, id, COMMAND_MODE);
}

BSP_CAN_Status_e DM_Start(BSP_CAN_Bus_e bus, uint8_t mode, uint32_t id)
{
    assert(mode == ((bus == GROUND_CAN) ? DM_Mode_MIT : DM_Mode_Pos_Speed));
    return Record_DM(bus, id, COMMAND_START);
}

BSP_CAN_Status_e CAN_Motor_DM_MIT(BSP_CAN_Bus_e bus, uint32_t id,
                               float angle, float speed, float kp, float kd, float torque)
{
    assert(bus == GROUND_CAN && torque == 0.0f);
    dm_angle = angle;
    dm_speed = speed;
    dm_kp = kp;
    dm_kd = kd;
    return Record_DM(bus, id, COMMAND_MIT);
}

void CAN_Motor_DM_Pos_Speed(BSP_CAN_Bus_e bus, uint32_t id, float angle, float speed)
{
    assert(bus == SKY_ARM_DM_CAN && speed > 0.0f);
    dm_angle = angle;
    dm_speed = speed;
    (void)Record_DM(bus, id, COMMAND_POS_SPEED);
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
           (bus == SKY_ARM_DM_CAN && id == SKY_ARM_DM_ID));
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
    BSP_CAN_Frame_t frame = {.id = 0x200U + SKY_ID, .length = 8U};
    frame.data[0] = (uint8_t)(ecd >> 8);
    frame.data[1] = (uint8_t)ecd;
    frame.data[2] = (uint8_t)((uint16_t)speed >> 8);
    frame.data[3] = (uint8_t)speed;
    frame.data[4] = (uint8_t)((uint16_t)current >> 8);
    frame.data[5] = (uint8_t)current;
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

static void Confirm_Sky_Hold(uint16_t ecd, uint16_t held_ecd, int16_t current)
{
    for (uint32_t elapsed = 0U; elapsed < 300U; elapsed++)
    {
        Feed_Sky(ecd, 0, current);
        sky_grip(0.5f);
        assert(sky_grip_state == SKY_GRIP_HOMING);
        tick_ms++;
    }
    Feed_Sky(held_ecd, 0, current);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOLDING);
}

static void test_sky_grip(void)
{
    DJI_Motor_t *const motors[] =
    {
        &motor_2006.ID1, &motor_2006.ID2, &motor_2006.ID3, &motor_2006.ID4,
        &motor_2006.ID5, &motor_2006.ID6, &motor_2006.ID7, &motor_2006.ID8
    };
    const uint32_t id = SKY_ID;
    sky_grip(0.5f);
    assert(dji_calls == 0U);
    sky_grip_init();
    assert(registrations == BSP_CAN_BUS_COUNT);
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
    const uint16_t start = 100U;
    const uint16_t contact = 8142U;
    const uint32_t slot = (id - 1U) % 4U;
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
    assert(motor->current_out < 0 && motor->current_out > -SKY_HOME_CURRENT_MA);
    sky_grip(100.0f);
    assert(motor->target_speed == -1260);

    Feed_Sky(contact + 20U, 0, SKY_HOME_CURRENT_MA + 1);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOMING);
    tick_ms++;
    Feed_Sky(contact + 20U, 0, SKY_HOME_CURRENT_MA);
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOMING);
    tick_ms++;
    Confirm_Sky_Hold(contact + 1U, contact, SKY_HOME_CURRENT_MA + 1);
    assert(motor->target_speed == -171 && motor->current_out == -(int16_t)SKY_HOLD_LIMIT_MA);
    Feed_Sky(contact - 5U, 0, 0);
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

    /* 起点外过流或当前周期缺少新反馈时，不能完成确认。 */
    for (uint32_t elapsed = 0U; elapsed <= 300U; elapsed++)
    {
        Feed_Sky(new_zero + 1U, 0, SKY_HOME_CURRENT_MA + 1);
        sky_grip(0.5f);
        assert(sky_grip_state == SKY_GRIP_HOMING);
        tick_ms++;
    }
    Feed_Sky(new_zero, 0, SKY_HOME_CURRENT_MA + 1);
    sky_grip(0.5f);
    tick_ms += 10000U;
    unsigned int seek_calls = dji_calls;
    sky_grip(0.5f);
    assert(sky_grip_state == SKY_GRIP_HOMING && dji_calls == seek_calls + 1U && motor->current_out < 0);
    Confirm_Sky_Hold(new_zero, new_zero, SKY_HOME_CURRENT_MA + 1);
    sky_grip(0.0f);
    assert(sky_grip_state == SKY_GRIP_IDLE && motor->current_out == 0);

    int32_t start_ecd = motor->total_ecd;
    uint16_t ecd = new_zero;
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
    Feed_Sky(ecd, -360, -(SKY_HOME_CURRENT_MA + 1));
    assert(start_ecd - motor->total_ecd == 1862743);
    sky_grip(100.0f);
    assert(sky_grip_state == SKY_GRIP_HOMING);

    tick_ms += 300U;
    ecd = (uint16_t)((ecd + 8191U) % 8192U);
    Feed_Sky(ecd, -360, -(SKY_HOME_CURRENT_MA + 1));
    sky_grip(100.0f);
    assert(sky_grip_state == SKY_GRIP_HOME_FAULT && motor->target_speed == 0 && motor->current_out == 0);
    assert(dji_frame.data[slot * 2U] == 0U && dji_frame.data[slot * 2U + 1U] == 0U);

    Feed_Sky(ecd, 0, -(SKY_HOME_CURRENT_MA + 1));
    sky_grip(0.5f);
    sky_release();
    assert(sky_grip_state == SKY_GRIP_HOME_FAULT && motor->current_out == 0);

    sky_grip_init();
    assert(sky_grip_state == SKY_GRIP_IDLE && motor->current_out == 0);
    assert(!sky_grip_confirm_zero());
    tick_ms = UINT32_MAX - 50U;
    Confirm_Sky_Zero(ecd, ecd);
    tick_ms = UINT32_MAX - 150U;
    Confirm_Sky_Hold(ecd, ecd, -(SKY_HOME_CURRENT_MA + 1));
    assert(motor->current_out == -(int16_t)SKY_HOLD_LIMIT_MA && dm_calls == 0U);

    /* 物块滑脱后即使仍在持续夹紧，碰到原行程上限也必须停电流。 */
    motor->total_ecd -= SKY_HOME_MAX_TRAVEL_ECD - 1;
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
    dm_calls = 0U;
    modes = 0U;
    delays = 0U;
    dm_status = BSP_CAN_BUSY;
    assert(ground_init() == BSP_CAN_BUSY && dm_calls == 1U && delays == 0U);
    dm_status = BSP_CAN_OK;
    dm_calls = 0U;
    assert(ground_init() == BSP_CAN_OK);
    assert(dm_calls == 4U && delays == 3U && modes == 1U);
    assert(dm_log[0] == COMMAND_STOP && dm_log[1] == COMMAND_MODE);
    assert(dm_log[2] == COMMAND_MIT && dm_log[3] == COMMAND_START);

    unsigned int sky_calls = dji_calls;
    ground_grip(0.3f);
    assert(dm_calls == 4U);
    received = true;
    feedback.position_rad = GROUND_MIN - 0.5f;
    ground_grip(0.3f);
    assert(ground_grip_state == GROUND_GRIP_APPROACH);
    assert(dm_kp == 0.0f && dm_speed == 0.3f * GROUND_DIR);

    feedback.position_rad = (GROUND_MIN + GROUND_MAX) * 0.5f;
    feedback.torque_nm = GROUND_TORQUE * 0.5f;
    ground_grip(0.3f);
    assert(ground_grip_state == GROUND_GRIP_POSITION_B);
    assert(dm_angle == GROUND_B && dm_speed == 0.0f && dm_kp == GROUND_KP && dm_kd == GROUND_KD);
    const float custom_angle = GROUND_B + 0.25f;
    ground_grip_to(0.3f, custom_angle);
    assert(ground_grip_state == GROUND_GRIP_POSITION_B && dm_angle == custom_angle);
    if (GROUND_TORQUE > 0.0f)
    {
        feedback.torque_nm = -GROUND_TORQUE * 2.0f;
        ground_grip_to(0.3f, custom_angle);
        assert(ground_grip_state == GROUND_GRIP_HOLDING && dm_angle == GROUND_A);
        feedback.position_rad = GROUND_MAX + 0.5f;
        feedback.torque_nm = 0.0f;
        ground_grip(0.3f);
        assert(ground_grip_state == GROUND_GRIP_HOLDING && dm_angle == GROUND_A);
    }
    else
    {
        feedback.torque_nm = 100.0f;
        ground_grip(0.3f);
        assert(ground_grip_state == GROUND_GRIP_POSITION_B && dm_angle == GROUND_B);
    }

    ground_grip(-0.3f);
    assert(ground_grip_state == GROUND_GRIP_OPENING && dm_log[dm_calls - 1U] == COMMAND_MIT);
    assert(dm_angle == GROUND_ZERO && dm_speed == 0.0f && dm_kp == GROUND_KP && dm_kd == GROUND_KD);
    feedback.position_rad = GROUND_MIN - 0.5f;
    feedback.torque_nm = 0.0f;
    ground_grip(100.0f);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_speed == GROUND_MAX_SPEED * GROUND_DIR);

    ground_grip(0.0f);
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_STARTING && dm_log[dm_calls - 1U] == COMMAND_START);
    feedback.position_rad = GROUND_ZERO;
    ground_release();
    assert(ground_grip_state == GROUND_GRIP_OPENING && dm_log[dm_calls - 1U] == COMMAND_MIT);
    assert(dm_angle == GROUND_ZERO && dm_speed == 0.0f && dm_kp == GROUND_KP && dm_kd == GROUND_KD);

    ground_grip(0.0f);
    assert(ground_grip_state == GROUND_GRIP_IDLE && dm_log[dm_calls - 1U] == COMMAND_STOP);
    feedback.position_rad = GROUND_MIN - 0.5f;
    ground_grip(0.3f);
    assert(ground_grip_state == GROUND_GRIP_STARTING && dm_log[dm_calls - 1U] == COMMAND_START);
    ground_grip(0.3f);
    assert(ground_grip_state == GROUND_GRIP_APPROACH && dm_kp == 0.0f);
    assert(modes == 1U && delays == 3U && dji_calls == sky_calls);
}

static void Test_Sky_Arm(void)
{
    const float initial_angle = 3.1741f;
    const float target = 1.618f;
    unsigned int start_dm = dm_calls;
    received = false;
    sky_init();
    unsigned int start_dji = dji_calls;
    unsigned int init_dm = dm_calls;
    if (SKY_ARM_DM_ID == 0U)
    {
        dm_turnback();
        dm_trun();
        assert(!dm_init_angle() && dm_calls == start_dm);
    }
    else
    {
        assert(init_dm == start_dm + 6U);
        assert(dm_log[start_dm] == COMMAND_MODE && dm_log[start_dm + 1U] == COMMAND_STOP);
        assert(dm_log[start_dm + 2U] == COMMAND_OVERCURRENT);
        assert(dm_log[start_dm + 3U] == COMMAND_POS_SPEED && dm_log[start_dm + 4U] == COMMAND_START);
        assert(dm_log[init_dm - 1U] == COMMAND_POS_SPEED && fabsf(dm_angle - initial_angle) < 0.00001f);
        assert(dm_speed == SKY_ARM_DM_MAX_RAD_S);
        assert(!dm_init_angle() && dm_calls == init_dm);
        dm_turnback();
        dm_trun();
        assert(dm_calls == init_dm + 2U && fabsf(dm_angle - initial_angle) < 0.00001f);

        received = true;
        feedback.position_rad = 0.4f;
        dm_turnback();
        assert(fabsf(dm_angle - initial_angle) < 0.00001f);
        unsigned int before_init = dm_calls;
        assert(dm_init_angle() && dm_calls == before_init);
        feedback.position_rad = 0.5f;
        assert(dm_init_angle() && dm_calls == before_init);
        sky_dm_set_speed_limit(0.6f);
        dm_trun();
        assert(fabsf(dm_angle - target) < 0.00001f && dm_speed == 0.6f);
        feedback.position_rad = 0.7f;
        dm_trun();
        assert(fabsf(dm_angle - target) < 0.00001f);

        const float entry_rad = target + 0.04f;
        feedback.position_rad = entry_rad;
        dm_trun();
        assert(dm_angle == entry_rad);
        feedback.position_rad = target + 0.02f;
        dm_trun();
        assert(dm_angle == entry_rad);
        feedback.position_rad = target + 0.06f;
        dm_trun();
        assert(dm_angle == target);

        dm_turnback();
        assert(fabsf(dm_angle - initial_angle) < 0.00001f && dm_speed == 0.6f);
    }

    m3508_turn();
    if ((SKY_ARM_M3508_ID == 0U) || ((SKY_ARM_M3508_DIR + 0) == 0))
    {
        assert(dji_calls == start_dji);
        return;
    }
    assert(dji_calls == start_dji + 1U && dji_frame.id == 0x1FFU);
    assert(dji_frame.data[6] == 0U && dji_frame.data[7] == 0U);

    BSP_CAN_Frame_t frame = {.id = 0x208U, .length = 8U};
    callbacks[SKY_ARM_M3508_CAN](SKY_ARM_M3508_CAN, &frame);
    m3508_turn();
    int32_t flip_target = 39328 * (SKY_ARM_M3508_DIR + 0);
    assert(motor_3508.ID8.target_ecd == flip_target);
    assert(motor_3508.ID8.current_out * (SKY_ARM_M3508_DIR + 0) > 0);
    frame.data[1] = 60U;
    callbacks[SKY_ARM_M3508_CAN](SKY_ARM_M3508_CAN, &frame);
    m3508_turn();
    assert(motor_3508.ID8.total_ecd == 60 && motor_3508.ID8.target_ecd == flip_target);
}

int main(void)
{
    DJI_Motor_Init();
    test_sky_grip();
    assert(grip_torque_check(-2.0f, 1.0f));
    assert(!grip_torque_check(1.0f, 1.0f));
    assert(!grip_torque_check(100.0f, 0.0f));
    test_ground_grip();
    Test_Sky_Arm();
    puts("Gripper and sky arm checks passed");
    return 0;
}
