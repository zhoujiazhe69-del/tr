#include "dm_motor.h"

#include "bsp_time.h"
#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <string.h>

uint8_t DM_Start_Cmd[8]       = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU };  // 起始帧
uint8_t DM_Stop_Cmd[8]        = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFDU };  // 停止帧
uint8_t DM_Save_Zone_Cmd[8]   = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFEU };  // 保存参数帧
uint8_t DM_Clear_Error_Cmd[8] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFBU };  // 清除错误帧

DM_Motor dm_motor;

/* 达妙 SDK 的型号量程表：https://github.com/dmBots/motor-sdk
 * 沿用本工程 DM4340 的 12.5 / 10 / 28；改过电机内部量程时同步此处。 */
static const DM_MIT_Config_t dm4340_config   = { 12.5f, 10.0f, 28.0f };
static const DM_MIT_Config_t dm10010l_config = { 12.5f, 25.0f, 200.0f };
static const DM_MIT_Config_t dm4310_config   = { 12.5f, 30.0f, 10.0f };
static const DM_MIT_Config_t *dm_bus_configs[BSP_CAN_BUS_COUNT][DM4310_ID + 1U];
static uint16_t dm_feedback_ids[BSP_CAN_BUS_COUNT][DM4310_ID + 1U];

const DM_MIT_Config_t *DM_Motor_Get_Config(uint32_t motor_id)
{
    switch (motor_id)
    {
        case DM4340p1_ID:
        case DM4340p2_ID:
            return &dm4340_config;
        case DM10010L_ID:
            return &dm10010l_config;
        case DM4310_ID:
            return &dm4310_config;
        default:
            return NULL;
    }
}

static DM_Motor_msg *DM_Motor_Find(DM_Motor *motors, uint32_t motor_id)
{
    switch (motor_id)
    {
        case DM4340p1_ID:
            return &motors->DM4340p1_ID1;
        case DM4340p2_ID:
            return &motors->DM4340p2_ID3;
        case DM10010L_ID:
            return &motors->DM10010L_ID2;
        case DM4310_ID:
            return &motors->DM4310_ID4;
        default:
            return NULL;
    }
}

BSP_CAN_Status_e DM_Motor_Set_Config(BSP_CAN_Bus_e can_bus, uint32_t motor_id, const DM_MIT_Config_t *config)
{
    DM_Motor_msg *motor = DM_Motor_Find(&dm_motor, motor_id);
    if (((unsigned int)can_bus >= BSP_CAN_BUS_COUNT) || (motor == NULL))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if ((config != NULL) && (!isfinite(config->p_max) || !isfinite(config->v_max) ||
                             !isfinite(config->t_max) || (config->p_max <= 0.0f) || (config->v_max <= 0.0f) || (config->t_max <= 0.0f)))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    UBaseType_t interrupt_mask         = taskENTER_CRITICAL_FROM_ISR();
    dm_bus_configs[can_bus][motor_id]  = config;
    dm_feedback_ids[can_bus][motor_id] = DMReturn_ID;
    if (motor->can_bus == can_bus)
    {
        motor->received = false;
    }
    taskEXIT_CRITICAL_FROM_ISR(interrupt_mask);
    return BSP_CAN_OK;
}

static const DM_MIT_Config_t *DM_Motor_Get_Bus_Config(BSP_CAN_Bus_e can_bus, uint32_t motor_id)
{
    if ((motor_id <= DM4310_ID) && (dm_bus_configs[can_bus][motor_id] != NULL))
    {
        return dm_bus_configs[can_bus][motor_id];
    }
    return DM_Motor_Get_Config(motor_id);
}

bool DM_Motor_Get_Feedback(BSP_CAN_Bus_e can_bus, uint32_t motor_id, DM_Motor_msg *feedback)
{
    DM_Motor_msg *motor = DM_Motor_Find(&dm_motor, motor_id);
    if ((feedback == NULL) || (motor == NULL) || ((unsigned int)can_bus >= BSP_CAN_BUS_COUNT))
    {
        return false;
    }

    /* 两块板 CAN 中断优先级均为 5，保存/恢复屏蔽值也适用于调度器启动前。 */
    UBaseType_t interrupt_mask = taskENTER_CRITICAL_FROM_ISR();
    *feedback                  = *motor;
    taskEXIT_CRITICAL_FROM_ISR(interrupt_mask);
    return feedback->received && (feedback->can_bus == can_bus);
}

/*--------------------------------------------------------------发送一帧DM电机数据--------------------------------------------------------------*/
static BSP_CAN_Status_e DM_CAN_Send_Frame(BSP_CAN_Bus_e can_bus, uint32_t send_id, const uint8_t send_data[8])
{
    BSP_CAN_Frame_t motor_tx_message = { 0 };

    if (send_data == NULL)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    motor_tx_message.id     = send_id;
    motor_tx_message.length = 8U;
    memcpy(motor_tx_message.data, send_data, sizeof(motor_tx_message.data));

    /* BSP内部负责选择hfdcan句柄、检查发送FIFO并构造FDCAN发送头 */
    return BSP_CAN_Send(can_bus, &motor_tx_message);
}

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (!isfinite(x) || !isfinite(x_min) || !isfinite(x_max) ||
        (x_max <= x_min) || (bits == 0U) || (bits > 16U))
    {
        return 0U;
    }
    float span   = x_max - x_min;
    float offset = x_min;

    if (x > x_max)
    {
        x = x_max;
    }
    else if (x < x_min)
    {
        x = x_min;
    }

    return (uint16_t)((x - offset) * ((float)((1UL << bits) - 1UL)) / span);
}

/*-----------------------------------------------------------达妙电机的不同控制模式---------------------------------------------------------*/
BSP_CAN_Status_e CAN_Motor_DM_MIT(BSP_CAN_Bus_e can_bus, uint32_t ID,
                                  float p_des, float v_des, float kp, float kd, float t_ff)
{
    uint8_t send_data_DM[8];

    uint16_t p_uint;
    uint16_t v_uint;
    uint16_t kp_uint;
    uint16_t kd_uint;
    uint16_t t_uint;

    if ((unsigned int)can_bus >= BSP_CAN_BUS_COUNT)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    const DM_MIT_Config_t *config = DM_Motor_Get_Bus_Config(can_bus, ID);
    if (config == NULL)
    {
        return BSP_CAN_UNSUPPORTED;
    }
    if (!isfinite(p_des) || !isfinite(v_des) || !isfinite(kp) || !isfinite(kd) || !isfinite(t_ff))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    p_uint  = float_to_uint(p_des, -config->p_max, config->p_max, 16U);
    v_uint  = float_to_uint(v_des, -config->v_max, config->v_max, 12U);
    kp_uint = float_to_uint(kp, 0.0f, 500.0f, 12U);
    kd_uint = float_to_uint(kd, 0.0f, 5.0f, 12U);
    t_uint  = float_to_uint(t_ff, -config->t_max, config->t_max, 12U);

    send_data_DM[0] = (uint8_t)(p_uint >> 8);
    send_data_DM[1] = (uint8_t)p_uint;
    send_data_DM[2] = (uint8_t)(v_uint >> 4);
    send_data_DM[3] = (uint8_t)(((v_uint & 0x0FU) << 4) | (kp_uint >> 8));
    send_data_DM[4] = (uint8_t)kp_uint;
    send_data_DM[5] = (uint8_t)(kd_uint >> 4);
    send_data_DM[6] = (uint8_t)(((kd_uint & 0x0FU) << 4) | (t_uint >> 8));
    send_data_DM[7] = (uint8_t)t_uint;

    return DM_CAN_Send_Frame(can_bus, ID, send_data_DM);
}

BSP_CAN_Status_e CAN_Motor_DM_Speed(BSP_CAN_Bus_e can_bus, uint32_t id, float speed_rad_s)
{
    if ((id > BSP_CAN_STANDARD_ID_MAX - 0x200U) || !isfinite(speed_rad_s))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    /* 与达妙 SDK 一致，速度为小端 float，后四字节补零。 */
    uint8_t data[8] = { 0 };
    memcpy(data, &speed_rad_s, sizeof(speed_rad_s));
    return DM_CAN_Send_Frame(can_bus, 0x200U + id, data);
}

void CAN_Motor_DM_Pos_Speed(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des)
{
    const uint8_t *p_des_bytes = (const uint8_t *)&p_des;
    const uint8_t *v_des_bytes = (const uint8_t *)&v_des;
    uint8_t send_data_DM[8];

    send_data_DM[0] = p_des_bytes[0];
    send_data_DM[1] = p_des_bytes[1];
    send_data_DM[2] = p_des_bytes[2];
    send_data_DM[3] = p_des_bytes[3];
    send_data_DM[4] = v_des_bytes[0];
    send_data_DM[5] = v_des_bytes[1];
    send_data_DM[6] = v_des_bytes[2];
    send_data_DM[7] = v_des_bytes[3];

    DM_CAN_Send_Frame(can_bus, 0x100U + ID, send_data_DM);
}

void CAN_Motor_DM_Pos_Speed_Current(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des, float i_des)
{
    const uint8_t *p_des_bytes = (const uint8_t *)&p_des;
    uint8_t send_data_DM[8];
    uint16_t v_uint;
    uint16_t i_uint;

    if (v_des < 0.0f)
    {
        v_des = 0.0f;
    }
    else if (v_des > 100.0f)
    {
        v_des = 100.0f;
    }

    if (i_des < 0.0f)
    {
        i_des = 0.0f;
    }
    else if (i_des > 1.0f)
    {
        i_des = 1.0f;
    }

    v_uint = (uint16_t)(v_des * 100.0f);
    i_uint = (uint16_t)(i_des * 10000.0f);

    send_data_DM[0] = p_des_bytes[0];
    send_data_DM[1] = p_des_bytes[1];
    send_data_DM[2] = p_des_bytes[2];
    send_data_DM[3] = p_des_bytes[3];
    send_data_DM[4] = (uint8_t)v_uint;
    send_data_DM[5] = (uint8_t)(v_uint >> 8);
    send_data_DM[6] = (uint8_t)i_uint;
    send_data_DM[7] = (uint8_t)(i_uint >> 8);

    DM_CAN_Send_Frame(can_bus, 0x300U + ID, send_data_DM);
}

/*----------------------------------------------------------操作达妙电机寄存器-------------------------------------------------------------*/
BSP_CAN_Status_e CAN_Motor_DM_Read_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid)
{
    if (motor_id > BSP_CAN_STANDARD_ID_MAX)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    const uint8_t data[8] = {
        (uint8_t)(motor_id & 0xFFU), (uint8_t)(motor_id >> 8), 0x33U, rid
    };
    return DM_CAN_Send_Frame(can_bus, 0x7FFU, data);
}

BSP_CAN_Status_e CAN_Motor_DM_Write_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value)
{
    uint8_t send_data[8];

    send_data[0] = (uint8_t)(motor_id & 0xFFU);
    send_data[1] = (uint8_t)((motor_id >> 8) & 0xFFU);
    send_data[2] = 0x55U;
    send_data[3] = rid;
    send_data[4] = (uint8_t)(value & 0xFFU);
    send_data[5] = (uint8_t)((value >> 8) & 0xFFU);
    send_data[6] = (uint8_t)((value >> 16) & 0xFFU);
    send_data[7] = (uint8_t)((value >> 24) & 0xFFU);

    return DM_CAN_Send_Frame(can_bus, 0x7FFU, send_data);
}

void CAN_Motor_DM_Save_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id)
{
    uint8_t send_data[8] = { 0 };

    send_data[0] = (uint8_t)(motor_id & 0xFFU);
    send_data[1] = (uint8_t)((motor_id >> 8) & 0xFFU);
    send_data[2] = 0xAAU;

    DM_CAN_Send_Frame(can_bus, 0x7FFU, send_data);
}

void CAN_Motor_DM_Write_Reg_Float(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, float value)
{
    uint32_t value_u32;

    memcpy(&value_u32, &value, sizeof(float));
    CAN_Motor_DM_Write_Reg(can_bus, motor_id, rid, value_u32);
}

BSP_CAN_Status_e CAN_Motor_DM_Write_Reg_Uint32(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value)
{
    return CAN_Motor_DM_Write_Reg(can_bus, motor_id, rid, value);
}

/*-----------------------------------------------------达妙电机反馈帧解析-----------------------------------------------------*/
void CAN_Motor_DM_Feedback_Update(BSP_CAN_Bus_e can_bus, DM_Motor *motor_data, const uint8_t *rx_data)
{
    if ((motor_data == NULL) || (rx_data == NULL) || ((unsigned int)can_bus >= BSP_CAN_BUS_COUNT))
    {
        return;
    }
    uint8_t id                    = rx_data[0] & 0x0FU;
    DM_Motor_msg *msg             = DM_Motor_Find(motor_data, id);
    const DM_MIT_Config_t *config = DM_Motor_Get_Bus_Config(can_bus, id);
    if ((msg == NULL) || (config == NULL))
    {
        return;
    }

    msg->ID           = id;
    msg->ERR          = (rx_data[0] >> 4) & 0x0FU;
    msg->position     = (int16_t)(((uint16_t)rx_data[1] << 8) | rx_data[2]);
    msg->speed        = (int16_t)(((uint16_t)rx_data[3] << 4) | (rx_data[4] >> 4));
    msg->torque       = (uint16_t)(((uint16_t)(rx_data[4] & 0x0FU) << 8) | rx_data[5]);
    msg->T_Mos        = rx_data[6];
    msg->T_Rotor      = rx_data[7];
    msg->position_rad = (float)(uint16_t)msg->position * (2.0f * config->p_max) / 65535.0f - config->p_max;
    msg->speed_rad_s  = (float)msg->speed * (2.0f * config->v_max) / 4095.0f - config->v_max;
    msg->torque_nm    = (float)msg->torque * (2.0f * config->t_max) / 4095.0f - config->t_max;
    msg->can_bus      = can_bus;
    msg->rx_ms        = BSP_GetTickMs();
    msg->received     = true;
}

/*----------------------------------------------------------设置达妙电机各种参数-----------------------------------------------------------*/
BSP_CAN_Status_e DM_Set_Mode(BSP_CAN_Bus_e can_bus, uint32_t id, uint8_t mode)
{
    if ((mode < DM_Mode_MIT) || (mode > DM_Mode_Pos_Speed_Current))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    return CAN_Motor_DM_Write_Reg_Uint32(can_bus, id, DM_REG_CTRL_MODE, mode);
}

void DM_Set_AccDec(BSP_CAN_Bus_e can_bus, uint32_t id, float acc, float dec)
{
    if ((acc <= 0.0f) || (dec <= 0.0f))
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_ACC, acc);
    BSP_DelayMs(5U);
    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_DEC, -dec);
}

void DM_Set_MaxSpeed(BSP_CAN_Bus_e can_bus, uint32_t id, float max_speed)
{
    if (max_speed <= 0.0f)
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_MAX_SPD, max_speed);
}

void DM_Set_Timeout(BSP_CAN_Bus_e can_bus, uint32_t id, uint32_t timeout)
{
    CAN_Motor_DM_Write_Reg_Uint32(can_bus, id, DM_REG_TIMEOUT, timeout);
}

void DM_Set_CurrentLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float oc_value)
{
    if ((oc_value <= 0.0f) || (oc_value >= 1.0f))
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_OC_VALUE, oc_value);
}

void DM_Set_TempLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float temp_limit)
{
    if ((temp_limit < 80.0f) || (temp_limit >= 200.0f))
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_OT_VALUE, temp_limit);
}

void DM_Save_Params(BSP_CAN_Bus_e can_bus, uint32_t id)
{
    CAN_Motor_DM_Save_Reg(can_bus, id);
}

/*-------------------------------------------------------------达妙电机发送命令帧------------------------------------------------------------*/
BSP_CAN_Status_e CAN_Motor_DM_Commom_Cmd(BSP_CAN_Bus_e can_bus, uint32_t ID, const uint8_t *cmd)
{
    return DM_CAN_Send_Frame(can_bus, ID, cmd);
}

BSP_CAN_Status_e DM_Start(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Start_Cmd);

        case DM_Mode_Pos_Speed:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Start_Cmd);

        case DM_Mode_Speed:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Start_Cmd);

        case DM_Mode_Pos_Speed_Current:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Start_Cmd);

        default:
            return BSP_CAN_INVALID_ARGUMENT;
    }
}

BSP_CAN_Status_e DM_Stop(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Stop_Cmd);

        case DM_Mode_Pos_Speed:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Stop_Cmd);

        case DM_Mode_Speed:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Stop_Cmd);

        case DM_Mode_Pos_Speed_Current:
            return CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Stop_Cmd);

        default:
            return BSP_CAN_INVALID_ARGUMENT;
    }
}

void DM_Save_Zone(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Save_Zone_Cmd);
            break;

        case DM_Mode_Pos_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Save_Zone_Cmd);
            break;

        case DM_Mode_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Save_Zone_Cmd);
            break;

        case DM_Mode_Pos_Speed_Current:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Save_Zone_Cmd);
            break;

        default:
            break;
    }
}

void DM_Clear_Error(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Clear_Error_Cmd);
            break;

        case DM_Mode_Pos_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Clear_Error_Cmd);
            break;

        case DM_Mode_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Clear_Error_Cmd);
            break;

        case DM_Mode_Pos_Speed_Current:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Clear_Error_Cmd);
            break;

        default:
            break;
    }
}

/*---------------------------------------------------------------DM电机接收回调---------------------------------------------------------------*/
static void DM_Motor_CAN_RxCallback(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *receive_message)
{
    if ((receive_message == NULL) || (receive_message->length != 8U) ||
        ((unsigned int)can_bus >= BSP_CAN_BUS_COUNT))
    {
        return;
    }

    const uint8_t *data = receive_message->data;
    const uint8_t id    = data[0] & 0x0FU;
    if (DM_Motor_Find(&dm_motor, id) == NULL)
    {
        return;
    }

    /* MST_ID 的读回值与应答帧 ID 一致。寄存器应答不更新位置缓存。 */
    if ((data[0] == id) && (data[1] == 0U))
    {
        if ((data[2] == 0x33U) && (data[3] == DM_REG_MST_ID))
        {
            const uint32_t feedback_id = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                         ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
            if ((feedback_id <= BSP_CAN_STANDARD_ID_MAX) && (feedback_id == receive_message->id))
            {
                dm_feedback_ids[can_bus][id] = (uint16_t)feedback_id;
            }
            return;
        }
        if ((data[2] == 0x55U) && ((data[3] == DM_REG_CTRL_MODE) || (data[3] == DM_REG_OC_VALUE)))
        {
            return;
        }
    }

    if (receive_message->id == dm_feedback_ids[can_bus][id])
    {
        CAN_Motor_DM_Feedback_Update(can_bus, &dm_motor, data);
    }
}

/*---------------------------------------------------------------DM电机初始化---------------------------------------------------------------*/
BSP_CAN_Status_e DM_Motor_InitBus(BSP_CAN_Bus_e bus)
{
    return BSP_CAN_RegisterRxCallback(bus, DM_Motor_CAN_RxCallback);
}

void DM_Motor_Init(void)
{
    (void)DM_Motor_InitBus(BSP_CAN_BUS_1);
    (void)DM_Motor_InitBus(BSP_CAN_BUS_2);
    (void)DM_Motor_InitBus(BSP_CAN_BUS_3);
}
