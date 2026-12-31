#include "bsp_can.h"
#include "bsp_can_port.h"
#include "board_config.h"

static BSP_CAN_RxCallback_t can_rx_callbacks[BSP_CAN_BUS_COUNT][BSP_CAN_RX_CALLBACK_MAX];

static BSP_CAN_Status_e BSP_CAN_CheckBus(BSP_CAN_Bus_e bus)
{
    if ((unsigned int)bus >= BSP_CAN_BUS_COUNT)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if ((unsigned int)bus >= board_config.can_bus_count)
    {
        return BSP_CAN_UNSUPPORTED;
    }
    return BSP_CAN_OK;
}

BSP_CAN_Status_e BSP_CAN_Start(BSP_CAN_Bus_e bus)
{
    BSP_CAN_Status_e status = BSP_CAN_CheckBus(bus);
    return status == BSP_CAN_OK ? BSP_CAN_PortStart(bus) : status;
}

BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    if (frame == NULL || frame->id > BSP_CAN_STANDARD_ID_MAX || frame->length > 8U)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    BSP_CAN_Status_e status = BSP_CAN_CheckBus(bus);
    return status == BSP_CAN_OK ? BSP_CAN_PortSend(bus, frame) : status;
}

BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e can_bus, BSP_CAN_RxCallback_t rx_callback)
{
    uint8_t callback_index;

    if ((unsigned int)can_bus >= BSP_CAN_BUS_COUNT)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    if ((unsigned int)can_bus >= board_config.can_bus_count)
    {
        return BSP_CAN_UNSUPPORTED;
    }

    /* 传入NULL时清空当前总线的全部接收回调，主要用于重新初始化或主机测试 */
    if (rx_callback == NULL)
    {
        memset(can_rx_callbacks[can_bus], 0, sizeof(can_rx_callbacks[can_bus]));
        return BSP_CAN_OK;
    }

    /* 重复注册同一个回调时直接返回成功，避免重复解析同一帧报文 */
    for (callback_index = 0U; callback_index < BSP_CAN_RX_CALLBACK_MAX; callback_index++)
    {
        if (can_rx_callbacks[can_bus][callback_index] == rx_callback)
        {
            return BSP_CAN_OK;
        }
    }

    /* 找到空闲位置后追加回调，不覆盖已经注册的其他设备回调 */
    for (callback_index = 0U; callback_index < BSP_CAN_RX_CALLBACK_MAX; callback_index++)
    {
        if (can_rx_callbacks[can_bus][callback_index] == NULL)
        {
            can_rx_callbacks[can_bus][callback_index] = rx_callback;
            return BSP_CAN_OK;
        }
    }

    return BSP_CAN_BUSY;
}

/* Called by the selected board's existing CAN receive interrupt. */
void BSP_CAN_DispatchRx(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    if (BSP_CAN_CheckBus(bus) != BSP_CAN_OK || frame == NULL)
    {
        return;
    }
    for (uint8_t index = 0U; index < BSP_CAN_RX_CALLBACK_MAX; index++)
    {
        if (can_rx_callbacks[bus][index] != NULL)
        {
            can_rx_callbacks[bus][index](bus, frame);
        }
    }
}
