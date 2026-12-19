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
    COMMAND_START
};

static unsigned int dm_calls;
static unsigned int dji_calls;
static unsigned int delays;
static int dm_log[8];
static float dm_angle;
static float dm_kp;
static float dm_kd;
static BSP_CAN_Status_e dm_status = BSP_CAN_OK;
static BSP_CAN_Frame_t dji_frame;
static BSP_CAN_RxCallback_t callbacks[BSP_CAN_BUS_COUNT];

void BSP_DelayMs(uint32_t ms)
{
    assert(ms == 5U);
    delays++;
}

static BSP_CAN_Status_e Record_DM(BSP_CAN_Bus_e bus, uint32_t id, int command)
{
    assert(bus == LIFT_CAN && id == LIFT1_ID);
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
    return Record_DM(bus, id, COMMAND_MODE);
}

BSP_CAN_Status_e DM_Start(BSP_CAN_Bus_e bus, uint8_t mode, uint32_t id)
{
    assert(mode == DM_Mode_MIT);
    return Record_DM(bus, id, COMMAND_START);
}

BSP_CAN_Status_e CAN_Motor_DM_MIT(BSP_CAN_Bus_e bus, uint32_t id,
                               float angle, float speed, float kp, float kd, float torque)
{
    assert(speed == 0.0f && torque == 0.0f);
    dm_angle = angle;
    dm_kp = kp;
    dm_kd = kd;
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

static void Feed_DJI(uint32_t id, uint16_t ecd, int16_t speed)
{
    BSP_CAN_Frame_t frame = {.id = 0x200U + id, .length = 8U};
    frame.data[0] = (uint8_t)(ecd >> 8);
    frame.data[1] = (uint8_t)ecd;
    frame.data[2] = (uint8_t)((uint16_t)speed >> 8);
    frame.data[3] = (uint8_t)speed;
    assert(callbacks[LIFT_CAN] != NULL);
    callbacks[LIFT_CAN](LIFT_CAN, &frame);
}

int main(void)
{
    DJI_Motor_t *const motors[] =
    {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    uint32_t id = LIFT2_ID;

    assert(LIFT_CAN == SKY_CAN);
    DJI_Motor_Init();
    if ((LIFT1_ID == 0U) && (id == 0U))
    {
        assert(lift_init() == BSP_CAN_OK);
        first_lift(1.0f);
        second_lift(1.0f);
        assert(dm_calls == 0U && dji_calls == 0U && delays == 0U);
        puts("Unconfigured lift IDs send no commands");
        return 0;
    }

    /* 初始化失败由返回值报告；再次初始化按顺序完成四条指令。 */
    dm_status = BSP_CAN_BUSY;
    assert(lift_init() == BSP_CAN_BUSY && dm_calls == 1U && delays == 0U);
    dm_status = BSP_CAN_OK;
    dm_calls = 0U;
    assert(lift_init() == BSP_CAN_OK);
    assert(dm_calls == 4U && delays == 3U);
    assert(dm_log[0] == COMMAND_STOP && dm_log[1] == COMMAND_MODE);
    assert(dm_log[2] == COMMAND_MIT && dm_log[3] == COMMAND_START);
    assert(dm_angle == 0.0f && dm_kp == 0.0f && dm_kd == 0.0f);

    first_lift(0.3f);
    assert(dm_angle == LIFT1_ZERO + 0.3f * LIFT1_DIR);
    assert(dm_kp == LIFT1_KP && dm_kd == LIFT1_KD);
    first_lift(-0.3f);
    assert(dm_angle == LIFT1_ZERO - 0.3f * LIFT1_DIR);
    first_lift(0.0f);
    assert(dm_angle == LIFT1_ZERO && dm_calls == 7U && dji_calls == 0U);

    assert(id >= 1U && id <= 8U);
    DJI_Motor_t *motor = motors[id - 1U];
    second_lift(0.5f);
    assert(motor->current_out == 0 && dji_calls == 1U);
    Feed_DJI(id, 1000U, 0);
    assert(motor->first_receive != 0U && motor->total_ecd == 0);

    /* 精确减速比下，输出轴 1 rad 约对应 25037.091 个转子编码计数。 */
    second_lift(1.0f);
    assert(motor->target_ecd == LIFT2_ZERO + 25037 * LIFT2_DIR);
    assert(motor->angle_pid->set == (float)motor->target_ecd && motor->current_out > 0);
    assert(dji_frame.id == ((id <= 4U) ? 0x200U : 0x1FFU));
    uint32_t slot = (id - 1U) % 4U;
    int16_t output = (int16_t)(((uint16_t)dji_frame.data[slot * 2U] << 8) | dji_frame.data[slot * 2U + 1U]);
    assert(output == motor->current_out);

    second_lift(-1.0f);
    assert(motor->target_ecd == LIFT2_ZERO - 25037 * LIFT2_DIR && motor->current_out < 0);
    Feed_DJI(id, 1100U, 300);
    second_lift(0.0f);
    assert(motor->target_ecd == LIFT2_ZERO);
    assert(motor->angle_pid->get == 100.0f && motor->speed_pid->get == 300.0f);
    assert(dm_calls == 7U && delays == 3U);
    puts("Lift initialization, independent targets, gear ratio and position feedback checks passed");
    return 0;
}
