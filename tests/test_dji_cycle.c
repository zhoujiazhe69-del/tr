#include <assert.h>
#include <stdio.h>

#include "dji_motor.h"

static BSP_CAN_Frame_t sent[8];
static BSP_CAN_Bus_e buses[8];
static unsigned int calls;
static BSP_CAN_Status_e first_status;

BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e bus, BSP_CAN_RxCallback_t callback)
{
    assert(bus < BSP_CAN_BUS_COUNT && callback != NULL);
    return BSP_CAN_OK;
}

BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    assert(calls < 8U && frame->length == 8U);
    buses[calls]  = bus;
    sent[calls++] = *frame;
    return (calls == 1U) ? first_status : BSP_CAN_OK;
}

static int16_t output(unsigned int index, unsigned int slot)
{
    const uint8_t *data = &sent[index].data[slot * 2U];
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static void set_speed(DJI_Motor_t *motor, int16_t rpm)
{
    PID_Init(motor->speed_pid, PID_SPEED, 1.0f, 0.0f, 0.0f, 10000.0f, 0.0f);
    motor->target_speed = rpm;
}

int main(void)
{
    DJI_Motor_Init();
    DJI_CAN_Send_Motor(BSP_CAN_BUS_COUNT, &motor_2006.ID2, ZERO_OUTPUT);
    DJI_CAN_Send_Motor(BSP_CAN_BUS_1, NULL, ZERO_OUTPUT);
    assert(calls == 0U);

    CAN1_Send_DJI_Motor(&motor_2006.ID2, ZERO_OUTPUT);
    assert(calls == 1U && output(0, 1) == 0);
    calls = 0U;

    /* 同一总线混用两种电机，另一路使用相同控制 ID。 */
    set_speed(&motor_3508.ID1, 300);
    set_speed(&motor_2006.ID2, -800);
    set_speed(&motor_3508.ID8, 600);
    set_speed(&motor_6020.ID5, -500);
    set_speed(&motor_2006.ID3, 700);
    DJI_Motor_BeginCycle();
    DJI_CAN_Send_Motor(BSP_CAN_BUS_1, &motor_3508.ID1, SPEED_CONTROL);
    CAN1_Send_DJI_Motor(&motor_2006.ID2, SPEED_CONTROL);
    CAN1_Send_DJI_Motor(&motor_3508.ID8, SPEED_CONTROL);
    CAN1_Send_DJI_Motor(&motor_6020.ID5, SPEED_CONTROL);
    CAN2_Send_DJI_Motor(&motor_2006.ID3, SPEED_CONTROL);
    assert(calls == 0U);
    assert(DJI_Motor_EndCycle() == BSP_CAN_OK && calls == 4U);
    assert(buses[0] == BSP_CAN_BUS_1 && sent[0].id == 0x200U);
    assert(output(0, 0) == 300 && output(0, 1) == -800 && output(0, 2) == 0);
    assert(buses[1] == BSP_CAN_BUS_1 && sent[1].id == 0x1FFU && output(1, 3) == 600);
    assert(buses[2] == BSP_CAN_BUS_1 && sent[2].id == 0x2FFU && output(2, 0) == -500);
    assert(buses[3] == BSP_CAN_BUS_2 && sent[3].id == 0x200U);
    assert(output(3, 0) == 0 && output(3, 1) == 0 && output(3, 2) == 700);

    /* 同一周期以最后一次指令为准，同组未更新的电机不能沿用旧电流。 */
    calls = 0U;
    DJI_Motor_BeginCycle();
    CAN1_Send_DJI_Motor(&motor_2006.ID2, SPEED_CONTROL);
    CAN1_Send_DJI_Motor(&motor_2006.ID2, ZERO_OUTPUT);
    assert(DJI_Motor_EndCycle() == BSP_CAN_OK && calls == 1U);
    assert(output(0, 0) == 0 && output(0, 1) == 0);

    /* CAN 忙时仍处理其他组，空周期不补发。 */
    calls        = 0U;
    first_status = BSP_CAN_BUSY;
    DJI_Motor_BeginCycle();
    CAN1_Send_DJI_Motor(&motor_3508.ID1, SPEED_CONTROL);
    CAN3_Send_DJI_Motor(&motor_3508.ID8, SPEED_CONTROL);
    assert(DJI_Motor_EndCycle() == BSP_CAN_BUSY && calls == 2U);
    assert(buses[1] == BSP_CAN_BUS_3 && output(1, 3) == 600);
    DJI_Motor_BeginCycle();
    assert(DJI_Motor_EndCycle() == BSP_CAN_OK && calls == 2U);
    CAN1_Send_DJI_Motor(&motor_2006.ID2, ZERO_OUTPUT);
    assert(calls == 3U && output(2, 0) == 0 && output(2, 1) == 0);
    puts("DJI grouped CAN cycle checks passed");
    return 0;
}
