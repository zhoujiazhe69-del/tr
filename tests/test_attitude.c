#include <assert.h>
#include <stdio.h>

#include "lift.h"
#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"

enum
{
    COMMAND_STOP,
    COMMAND_MODE,
    COMMAND_MIT,
    COMMAND_QUERY,
    COMMAND_START
};

static unsigned int dm_calls;
static unsigned int dji_calls;
static unsigned int delays;
static uint32_t tick_ms;
uint32_t test_irq_mask;
static int dm_log[32];
static float dm_angle;
static float dm_speed;
static float dm_kp;
static float dm_kd;
static float dm_torque;
static BSP_CAN_Status_e dm_status = BSP_CAN_OK;
static DM_Motor_msg lift_feedback;
static BSP_CAN_Frame_t dji_frame;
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

bool DM_Motor_Get_Feedback(BSP_CAN_Bus_e bus, uint32_t id, DM_Motor_msg *feedback)
{
    assert(bus == LIFT1_CAN && id == LIFT1_ID);
    *feedback = lift_feedback;
    return feedback->received;
}

static BSP_CAN_Status_e Record_DM(BSP_CAN_Bus_e bus, uint32_t id, int command)
{
    assert(bus == LIFT1_CAN && id == LIFT1_ID);
    assert(dm_calls < sizeof(dm_log) / sizeof(dm_log[0]));
    dm_log[dm_calls++] = command;
    return dm_status;
}

BSP_CAN_Status_e DM_Motor_Set_Config(BSP_CAN_Bus_e bus, uint32_t id, const DM_MIT_Config_t *config)
{
    assert(bus == LIFT1_CAN && id == LIFT1_ID && config == NULL);
    return BSP_CAN_OK;
}

BSP_CAN_Status_e DM_Stop(BSP_CAN_Bus_e bus, uint8_t mode, uint32_t id)
{
    assert(mode == DM_Mode_MIT);
    return Record_DM(bus, id, COMMAND_STOP);
}

BSP_CAN_Status_e DM_Set_Mode(BSP_CAN_Bus_e bus, uint32_t id, uint8_t mode)
{
    assert(mode == DM_Mode_MIT);
    return Record_DM(bus, id, COMMAND_MODE);
}

BSP_CAN_Status_e DM_Start(BSP_CAN_Bus_e bus, uint8_t mode, uint32_t id)
{
    assert(mode == DM_Mode_MIT);
    return Record_DM(bus, id, COMMAND_START);
}

BSP_CAN_Status_e CAN_Motor_DM_Read_Reg(BSP_CAN_Bus_e bus, uint32_t id, uint8_t rid)
{
    assert(rid == DM_REG_MST_ID);
    return Record_DM(bus, id, COMMAND_QUERY);
}

BSP_CAN_Status_e CAN_Motor_DM_MIT(BSP_CAN_Bus_e bus, uint32_t id,
                                  float angle, float speed, float kp, float kd, float torque)
{
    dm_angle  = angle;
    dm_speed  = speed;
    dm_kp     = kp;
    dm_kd     = kd;
    dm_torque = torque;
    return Record_DM(bus, id, COMMAND_MIT);
}

BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    assert(bus == LIFT_CAN && frame != NULL && frame->length == 8U);
    dji_frame = *frame;
    dji_calls++;
    return BSP_CAN_OK;
}

BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e bus, BSP_CAN_RxCallback_t callback)
{
    assert((unsigned int)bus < BSP_CAN_BUS_COUNT);
    callbacks[bus] = callback;
    return BSP_CAN_OK;
}

static void Feed_DJI_Current(uint32_t id, uint16_t ecd, int16_t speed, int16_t current)
{
    BSP_CAN_Frame_t frame = { .id = 0x200U + id, .length = 8U };
    frame.data[0]         = (uint8_t)(ecd >> 8);
    frame.data[1]         = (uint8_t)ecd;
    frame.data[2]         = (uint8_t)((uint16_t)speed >> 8);
    frame.data[3]         = (uint8_t)speed;
    frame.data[4]         = (uint8_t)((uint16_t)current >> 8);
    frame.data[5]         = (uint8_t)current;
    assert(callbacks[LIFT_CAN] != NULL);
    callbacks[LIFT_CAN](LIFT_CAN, &frame);
}

static void Feed_DJI(uint32_t id, uint16_t ecd, int16_t speed)
{
    Feed_DJI_Current(id, ecd, speed, 0);
}

int main(void)
{
    DJI_Motor_t *const motors[] = {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    uint32_t id = LIFT2_ID;

    assert(LIFT_CAN == BSP_CAN_BUS_1 && LIFT1_CAN == BSP_CAN_BUS_2);
    assert(DJI_Motor_InitBus(LIFT_CAN) == BSP_CAN_OK);
    assert(callbacks[BSP_CAN_BUS_1] != NULL && callbacks[BSP_CAN_BUS_2] == NULL);
    if ((LIFT1_ID == 0U) && (id == 0U))
    {
        assert(lift_init() == BSP_CAN_OK);
        first_lift(1.0f);
        assert(first_lift_stop() == BSP_CAN_OK);
        second_lift(1.0f);
        second_lift_stop();
        assert(!second_lift_run(LIFT2_LEVEL_1, 0));
        assert(!second_lift_run(LIFT2_LEVEL_2, 5000) && !second_lift_run(LIFT2_LEVEL_3, 9000));
        assert(dm_calls == 0U && dji_calls == 0U && delays == 0U);
        puts("Unconfigured lift IDs send no commands");
        return 0;
    }

    /* 初始化失败由返回值报告；再次初始化按顺序完成四条指令。 */
    dm_status = BSP_CAN_BUSY;
    assert(lift_init() == BSP_CAN_BUSY && dm_calls == 2U && delays == 1U);
    dm_status = BSP_CAN_OK;
    dm_calls  = 0U;
    delays    = 0U;
    assert(lift_init() == BSP_CAN_OK);
    assert(dm_calls == 4U && delays == 3U);
    assert(dm_log[0] == COMMAND_STOP && dm_log[1] == COMMAND_MODE);
    assert(dm_log[2] == COMMAND_MIT && dm_log[3] == COMMAND_START);
    assert(dm_angle == 0.0f && dm_kp == 0.0f && dm_kd == 0.0f);
    assert(dm_speed == 0.0f && dm_torque == 0.0f);

    lift_feedback = (DM_Motor_msg){ .received = true, .ERR = 1U, .position_rad = LIFT1_MID_RAD };
    first_lift(LIFT1_HIGH_RAD);
    assert(dm_angle == LIFT1_ZERO + LIFT1_HIGH_RAD * LIFT1_DIR);
    assert(dm_kp == LIFT1_KP && dm_kd == LIFT1_KD);
    assert(dm_speed > 0.0f && dm_torque == LIFT1_TORQUE_FF_NM);
    first_lift(LIFT1_MID_RAD);
    assert(dm_angle == LIFT1_MID_RAD && dm_speed == 0.0f);
    first_lift(LIFT1_LOW_RAD);
    assert(dm_angle == LIFT1_ZERO && dm_speed < 0.0f && dm_calls == 7U && dji_calls == 0U);

    assert(id >= 1U && id <= 8U);
    DJI_Motor_t *motor = motors[id - 1U];
    second_lift(0.5f);
    assert(motor->current_out == 0 && dji_calls == 1U);
    assert(!second_lift_run(LIFT2_LEVEL_3, LIFT2_LEVEL_3_ECD) && motor->current_out == 0);
    Feed_DJI(id, 1000U, 0);
    assert(motor->first_receive != 0U && motor->total_ecd == 0);

    /* 精确减速比下，输出轴 1 rad 约对应 25037.091 个转子编码计数。 */
    second_lift(1.0f);
    assert(motor->target_ecd == LIFT2_ZERO + 25037 * LIFT2_DIR);
    assert(motor->angle_pid->set == (float)motor->target_ecd && motor->current_out > 0);
    assert(dji_frame.id == ((id <= 4U) ? 0x200U : 0x1FFU));
    uint32_t slot  = (id - 1U) % 4U;
    int16_t output = (int16_t)(((uint16_t)dji_frame.data[slot * 2U] << 8) | dji_frame.data[slot * 2U + 1U]);
    assert(output == motor->current_out);

    second_lift(-1.0f);
    assert(motor->target_ecd == LIFT2_ZERO - 25037 * LIFT2_DIR && motor->current_out < 0);
    Feed_DJI(id, 1100U, 300);
    second_lift(0.0f);
    assert(motor->target_ecd == LIFT2_ZERO);
    assert(motor->angle_pid->get == 100.0f && motor->speed_pid->get == 300.0f);
    assert(dm_calls == 7U && delays == 3U);

    assert(!second_lift_run((Lift2_Level_e)4, 9000));
    assert(!second_lift_run(LIFT2_LEVEL_2, -1));
    assert(!second_lift_run(LIFT2_LEVEL_3, LIFT2_LEVEL_3_ECD));
    assert(motor->target_speed == (int16_t)(LIFT2_ZERO_RPM * LIFT2_RATIO));
    assert(motor->speed_pid->max_out == LIFT2_ZERO_LIMIT_RAW);

    const int16_t blocked = -(LIFT2_ZERO_CURRENT_RAW + 1);
    Feed_DJI_Current(id, 1101U, 0, -blocked);
    assert(!second_lift_run(LIFT2_LEVEL_2, LIFT2_LEVEL_2_ECD));
    for (uint32_t elapsed = 0U; elapsed < LIFT2_ZERO_CONFIRM_MS; elapsed += 2U)
    {
        tick_ms += 2U;
        Feed_DJI_Current(id, 1102U, 0, -blocked);
        assert(!second_lift_run(LIFT2_LEVEL_1, 0));
    }

    Feed_DJI_Current(id, 1103U, 0, blocked);
    assert(!second_lift_run(LIFT2_LEVEL_1, 0));
    tick_ms += LIFT2_ZERO_CONFIRM_MS;
    assert(!second_lift_run(LIFT2_LEVEL_1, 0));  // 旧帧不能完成确认
    Feed_DJI_Current(id, 1104U, 0, blocked);
    assert(!second_lift_run(LIFT2_LEVEL_1, 0));
    tick_ms += LIFT2_ZERO_CONFIRM_MS - 1U;
    Feed_DJI_Current(id, 1105U, 0, blocked);
    assert(!second_lift_run(LIFT2_LEVEL_2, LIFT2_LEVEL_2_ECD));
    assert(!second_lift_run(LIFT2_LEVEL_1, 0));  // 两帧之间重复轮询不丢掉计时
    tick_ms++;
    const uint16_t zero_single_ecd = 1106U;
    Feed_DJI_Current(id, zero_single_ecd, 0, blocked);
    test_irq_mask = 1U;
    assert(!second_lift_run(LIFT2_LEVEL_3, LIFT2_LEVEL_3_ECD));
    assert(test_irq_mask == 1U && motor->current_out == 0);
    test_irq_mask          = 0U;
    const int32_t zero_ecd = motor->total_ecd;

    assert(!second_lift_home_position_ecd(10.0f, -20146, 4000U));
    assert(motor->target_ecd == zero_ecd - 20146);
    assert(second_lift_run(LIFT2_LEVEL_3, LIFT2_LEVEL_3_ECD));
    assert(motor->target_ecd == zero_ecd + 316467);
    assert(second_lift_run(LIFT2_LEVEL_2, LIFT2_LEVEL_2_ECD));
    assert(motor->target_ecd == zero_ecd + 149626);
    assert(!second_lift_run(LIFT2_LEVEL_3, INT32_MAX));
    assert(motor->target_ecd == zero_ecd + 149626);

    /* 小位移模拟 2、3 档互切，再直接回 1 档的原零点。 */
    const int32_t level_2 = 500;
    const int32_t level_3 = 900;
    Feed_DJI(id, (uint16_t)(zero_single_ecd + level_2), 0);
    assert(second_lift_run(LIFT2_LEVEL_2, level_2));
    for (unsigned int cycle = 0U; cycle < 3U; ++cycle)
    {
        assert(second_lift_run(LIFT2_LEVEL_3, level_3));
        assert(motor->target_ecd == zero_ecd + level_3 && motor->current_out > 0);
        Feed_DJI(id, (uint16_t)(zero_single_ecd + level_3), 0);

        assert(second_lift_run(LIFT2_LEVEL_2, level_2));
        assert(motor->target_ecd == zero_ecd + level_2 && motor->current_out < 0);
        Feed_DJI(id, (uint16_t)(zero_single_ecd + level_2), 0);
    }
    assert(second_lift_run(LIFT2_LEVEL_1, 0));
    assert(motor->target_ecd == zero_ecd && motor->current_out < 0);
    assert(motor->speed_pid->max_out == M3508_OUTPUT_MAX);
    Feed_DJI(id, zero_single_ecd, 0);
    assert(second_lift_run(LIFT2_LEVEL_3, LIFT2_LEVEL_3_ECD));
    assert(motor->target_ecd == zero_ecd + 316467 && motor->current_out > 0);

    /* 退出抬升模式清除两级输出，切回后沿用已经确认的零点。 */
    assert(first_lift_stop() == BSP_CAN_OK && dm_calls == 8U);
    lift_feedback.ERR   = 4U;
    lift_feedback.rx_ms = tick_ms;
    first_lift(LIFT1_HIGH_RAD);
    assert(dm_calls == 9U && dm_kp == 0.0f && dm_torque == 0.0f);
    tick_ms += 100U;
    lift_feedback.ERR   = 0U;
    lift_feedback.rx_ms = tick_ms;
    first_lift(LIFT1_HIGH_RAD);
    assert(dm_calls == 10U && dm_log[9] == COMMAND_START);
    lift_feedback.ERR = 1U;
    first_lift(LIFT1_HIGH_RAD);
    assert(dm_calls == 11U && dm_kp == LIFT1_KP && dm_angle == LIFT1_HIGH_RAD);
    tick_ms += 100U;
    first_lift(LIFT1_HIGH_RAD);
    assert(dm_log[dm_calls - 1U] == COMMAND_START);
    first_lift(LIFT1_HIGH_RAD);
    assert(dm_calls == 13U && dm_kp == 0.0f);
    assert(dm_speed == 0.0f && dm_kp == 0.0f && dm_kd == 0.0f && dm_torque == 0.0f);
    second_lift_stop();
    assert(motor->current_out == 0);
    assert(second_lift_run(LIFT2_LEVEL_1, 0) && motor->target_ecd == zero_ecd);
    const int32_t held_ecd = motor->total_ecd;
    second_lift_hold();
    assert(motor->target_ecd == held_ecd && motor->current_out == 0);
    Feed_DJI(id, (uint16_t)(zero_single_ecd + 100U), 0);
    second_lift_hold();
    assert(motor->target_ecd == held_ecd && motor->current_out < 0);
    assert(!second_lift_position_ecd(-53542, 256U));
    assert(motor->target_ecd == -53542 && motor->current_out < 0);
    const int32_t arrived_ecd = motor->total_ecd;
    assert(second_lift_position_ecd(arrived_ecd, 0U));
    tick_ms += 100U;
    assert(!second_lift_position_ecd(arrived_ecd, 0U) && motor->current_out == 0);
    second_lift_init();
    assert(!second_lift_run(LIFT2_LEVEL_3, LIFT2_LEVEL_3_ECD));
    assert(motor->target_speed < 0 && motor->speed_pid->max_out == LIFT2_ZERO_LIMIT_RAW);

    second_lift_init();
    assert(!second_lift_home_position_ecd(10.0f, -20146, 4000U));
    assert(motor->target_speed > 0 && motor->speed_pid->max_out == LIFT2_ZERO_LIMIT_RAW);

    /* 即使启动时 CAN 一直忙，等待遥控也能逐步完成配置、使能。 */
    dm_calls  = 0U;
    dm_status = BSP_CAN_BUSY;
    assert(lift_init() == BSP_CAN_BUSY);
    dm_calls               = 0U;
    dm_status              = BSP_CAN_OK;
    lift_feedback.received = false;
    for (int i = 0; i < 4; i++)
    {
        tick_ms += 5U;
        first_lift_standby();
    }
    assert(dm_calls == 4U && dm_log[0] == COMMAND_STOP && dm_log[1] == COMMAND_MODE);
    assert(dm_log[2] == COMMAND_MIT && dm_log[3] == COMMAND_START);
    tick_ms += 20U;
    first_lift_standby();
    assert(dm_log[4] == COMMAND_QUERY);
    tick_ms += 80U;
    first_lift_standby();
    assert(dm_log[5] == COMMAND_START);
    lift_feedback = (DM_Motor_msg){ .received = true, .ERR = 1U, .rx_ms = tick_ms };
    first_lift_standby();
    assert(dm_log[6] == COMMAND_MIT && dm_kp == 0.0f && dm_torque == 0.0f);
    first_lift(LIFT1_HIGH_RAD);
    assert(dm_log[7] == COMMAND_MIT && dm_kp == LIFT1_KP && dm_angle == LIFT1_HIGH_RAD);

    lift_feedback.position_rad = LIFT1_MID_RAD;
    first_lift_hold();
    assert(dm_angle == LIFT1_MID_RAD && dm_speed == 0.0f && dm_kp == LIFT1_KP);
    lift_feedback.position_rad -= 0.1f;
    first_lift_hold();
    assert(dm_angle == LIFT1_MID_RAD && dm_speed == 0.0f && dm_torque == LIFT1_TORQUE_FF_NM);

    puts("Lift initialization, current-based zero and relative level checks passed");
    return 0;
}
