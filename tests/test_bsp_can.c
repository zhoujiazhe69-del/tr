#include <assert.h>
#include <stdio.h>
#include "bsp_can_port.h"
#include "board_config.h"

/* A reduced-capability fixture checks that unused logical buses stay isolated. */
const Board_Config_t board_config = { .name = "test", .can_bus_count = 2U };
static unsigned int port_calls;
static unsigned int received_a;
static unsigned int received_b;
static BSP_CAN_Status_e port_status = BSP_CAN_OK;
static BSP_CAN_Frame_t sent;

BSP_CAN_Status_e BSP_CAN_PortStart(BSP_CAN_Bus_e bus)
{
    assert(bus == BSP_CAN_BUS_1 || bus == BSP_CAN_BUS_2);
    port_calls++;
    return port_status;
}
BSP_CAN_Status_e BSP_CAN_PortSend(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    assert(bus == BSP_CAN_BUS_2);
    sent = *frame;
    port_calls++;
    return port_status;
}
static void receiver_a(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    assert(bus == BSP_CAN_BUS_2 && frame->id == 0x201U);
    received_a++;
}
static void receiver_b(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    assert(bus == BSP_CAN_BUS_2 && frame->data[7] == 42U);
    received_b++;
}

int main(void)
{
    BSP_CAN_Frame_t frame = { .id = 0x201U, .length = 8U, .data = { 0, 1, 2, 3, 4, 5, 6, 42 } };
    assert(BSP_CAN_Start((BSP_CAN_Bus_e)-1) == BSP_CAN_INVALID_ARGUMENT);
    assert(BSP_CAN_Start(BSP_CAN_BUS_COUNT) == BSP_CAN_INVALID_ARGUMENT);
    assert(BSP_CAN_Start(BSP_CAN_BUS_3) == BSP_CAN_UNSUPPORTED);
    assert(BSP_CAN_Send(BSP_CAN_BUS_3, &frame) == BSP_CAN_UNSUPPORTED);
    assert(BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_3, receiver_a) == BSP_CAN_UNSUPPORTED);
    assert(BSP_CAN_Send(BSP_CAN_BUS_2, NULL) == BSP_CAN_INVALID_ARGUMENT);
    frame.length = 9U;
    assert(BSP_CAN_Send(BSP_CAN_BUS_2, &frame) == BSP_CAN_INVALID_ARGUMENT);
    frame.length = 8U;
    frame.id     = 0x800U;
    assert(BSP_CAN_Send(BSP_CAN_BUS_2, &frame) == BSP_CAN_INVALID_ARGUMENT);
    assert(port_calls == 0U);

    frame.id    = 0x201U;
    port_status = BSP_CAN_ERROR;
    assert(BSP_CAN_Start(BSP_CAN_BUS_1) == BSP_CAN_ERROR);
    port_status = BSP_CAN_BUSY;
    assert(BSP_CAN_Send(BSP_CAN_BUS_2, &frame) == BSP_CAN_BUSY);
    assert(memcmp(&sent, &frame, sizeof(frame)) == 0);
    port_status = BSP_CAN_OK;
    assert(BSP_CAN_Send(BSP_CAN_BUS_2, &frame) == BSP_CAN_OK);

    assert(BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_2, receiver_a) == BSP_CAN_OK);
    assert(BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_2, receiver_a) == BSP_CAN_OK);
    assert(BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_2, receiver_b) == BSP_CAN_OK);
    BSP_CAN_DispatchRx(BSP_CAN_BUS_1, &frame);
    BSP_CAN_DispatchRx((BSP_CAN_Bus_e)-1, &frame);
    BSP_CAN_DispatchRx(BSP_CAN_BUS_2, NULL);
    assert(received_a == 0U && received_b == 0U);
    BSP_CAN_DispatchRx(BSP_CAN_BUS_2, &frame);
    assert(received_a == 1U && received_b == 1U);
    assert(BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_2, NULL) == BSP_CAN_OK);
    BSP_CAN_DispatchRx(BSP_CAN_BUS_2, &frame);
    assert(received_a == 1U && received_b == 1U);
    puts("CAN capability, validation and callback checks passed");
}
