#include "bsp_can_port.h"
#include "can.h"

#define BSP_CAN_FILTER_SPLIT_BANK       14U                     //CAN1使用0~13，CAN2使用14~27
#define BSP_CAN_FILTER_IDE_RTR_MASK     0x0006U                 //仅接受标准数据帧

/*----------------------------------------------------------逻辑CAN编号映射HAL句柄----------------------------------------------------------*/
static CAN_HandleTypeDef *BSP_CAN_Get_Handle(BSP_CAN_Bus_e can_bus)
{
    if (can_bus == BSP_CAN_BUS_1)
    {
        return &hcan1;
    }
    else if (can_bus == BSP_CAN_BUS_2)
    {
        return &hcan2;
    }

    return NULL;
}

static BSP_CAN_Status_e BSP_CAN_Check_PortBus(BSP_CAN_Bus_e can_bus)
{
    if ((unsigned int)can_bus >= BSP_CAN_BUS_COUNT)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if (can_bus == BSP_CAN_BUS_3)
    {
        return BSP_CAN_UNSUPPORTED;
    }

    return BSP_CAN_OK;
}

/*---------------------------------------------------------------启动CAN总线---------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_PortStart(BSP_CAN_Bus_e can_bus)
{
    BSP_CAN_Status_e status = BSP_CAN_Check_PortBus(can_bus);
    CAN_FilterTypeDef filter = {0};
    CAN_HandleTypeDef *hcan;
    HAL_CAN_StateTypeDef state;

    if (status != BSP_CAN_OK)
    {
        return status;
    }

    hcan = BSP_CAN_Get_Handle(can_bus);
    state = HAL_CAN_GetState(hcan);
    if (state == HAL_CAN_STATE_READY)
    {
        filter.FilterBank           = (can_bus == BSP_CAN_BUS_1) ? 0U : BSP_CAN_FILTER_SPLIT_BANK;
        filter.FilterMode           = CAN_FILTERMODE_IDMASK;
        filter.FilterScale          = CAN_FILTERSCALE_32BIT;
        filter.FilterMaskIdLow      = BSP_CAN_FILTER_IDE_RTR_MASK;
        filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
        filter.FilterActivation     = ENABLE;
        filter.SlaveStartFilterBank = BSP_CAN_FILTER_SPLIT_BANK;

        if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
        {
            return BSP_CAN_ERROR;
        }
        if (HAL_CAN_Start(hcan) != HAL_OK)
        {
            return BSP_CAN_ERROR;
        }
    }
    else if (state != HAL_CAN_STATE_LISTENING)
    {
        return BSP_CAN_ERROR;
    }

    if (HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        /* 本次启动失败时退回就绪状态，允许上层再次启动。 */
        if (state == HAL_CAN_STATE_READY)
        {
            (void)HAL_CAN_Stop(hcan);
        }
        return BSP_CAN_ERROR;
    }

    return BSP_CAN_OK;
}

/*---------------------------------------------------------------发送CAN报文---------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_PortSend(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *frame)
{
    BSP_CAN_Status_e status = BSP_CAN_Check_PortBus(can_bus);
    CAN_TxHeaderTypeDef header = {0};
    CAN_HandleTypeDef *hcan;
    uint32_t mailbox;
    uint32_t interrupt_mask;
    HAL_StatusTypeDef result;

    if ((frame == NULL) || (frame->id > BSP_CAN_STANDARD_ID_MAX) || (frame->length > 8U))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if (status != BSP_CAN_OK)
    {
        return status;
    }

    hcan = BSP_CAN_Get_Handle(can_bus);
    if (HAL_CAN_GetState(hcan) != HAL_CAN_STATE_LISTENING)
    {
        return BSP_CAN_ERROR;
    }

    header.StdId = frame->id;
    header.IDE   = CAN_ID_STD;
    header.RTR   = CAN_RTR_DATA;
    header.DLC   = frame->length;

    /* 邮箱检查和写入作为一个短操作，避免任务与中断同时占用同一邮箱。 */
    interrupt_mask = __get_PRIMASK();
    __disable_irq();
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
    {
        __set_PRIMASK(interrupt_mask);
        return BSP_CAN_BUSY;
    }
    result = HAL_CAN_AddTxMessage(hcan, &header, frame->data, &mailbox);
    __set_PRIMASK(interrupt_mask);

    if (result == HAL_OK)
    {
        return BSP_CAN_OK;
    }
    return (result == HAL_BUSY) ? BSP_CAN_BUSY : BSP_CAN_ERROR;
}

/*---------------------------------------------------------------CAN接收回调---------------------------------------------------------------*/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    BSP_CAN_Frame_t frame;
    BSP_CAN_Bus_e can_bus;

    if (hcan == &hcan1)
    {
        can_bus = BSP_CAN_BUS_1;
    }
    else if (hcan == &hcan2)
    {
        can_bus = BSP_CAN_BUS_2;
    }
    else
    {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        memset(&frame, 0, sizeof(frame));
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, frame.data) != HAL_OK)
        {
            break;
        }
        if ((header.IDE != CAN_ID_STD) || (header.RTR != CAN_RTR_DATA) ||
            (header.StdId > BSP_CAN_STANDARD_ID_MAX) || (header.DLC > 8U))
        {
            continue;
        }

        frame.id     = header.StdId;
        frame.length = (uint8_t)header.DLC;
        BSP_CAN_DispatchRx(can_bus, &frame);
    }
}
