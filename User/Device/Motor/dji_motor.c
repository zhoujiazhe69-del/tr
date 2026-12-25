#include "dji_motor.h"

#include <stdbool.h>
#include <string.h>

#define DJI_SEND_ID_200                 0x200U                  //M2006、M3508的ID1~4发送标识符
#define DJI_SEND_ID_1FF                 0x1FFU                  //M2006、M3508的ID5~8和GM6020的ID1~4发送标识符
#define DJI_SEND_ID_2FF                 0x2FFU                  //GM6020的ID5~7发送标识符
#define DJI_FEEDBACK_ID_MIN             0x201U                  //最小反馈标识符
#define DJI_FEEDBACK_ID_MAX             0x20BU                  //最大反馈标识符

#define DJI_MOTOR_INIT(type, id, speed, angle)    \
    {                                             \
        .motor_type = (type),                     \
        .motor_id   = (id),                       \
        .speed_pid  = &(speed),                   \
        .angle_pid  = &(angle),                   \
    }

/*---------------------------------------------------------------定义三种电机对象---------------------------------------------------------------*/
M2006 motor_2006 =
{
    .ID1 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 1U, motor_2006_speed.ID1, motor_2006_angle.ID1),
    .ID2 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 2U, motor_2006_speed.ID2, motor_2006_angle.ID2),
    .ID3 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 3U, motor_2006_speed.ID3, motor_2006_angle.ID3),
    .ID4 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 4U, motor_2006_speed.ID4, motor_2006_angle.ID4),
    .ID5 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 5U, motor_2006_speed.ID5, motor_2006_angle.ID5),
    .ID6 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 6U, motor_2006_speed.ID6, motor_2006_angle.ID6),
    .ID7 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 7U, motor_2006_speed.ID7, motor_2006_angle.ID7),
    .ID8 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 8U, motor_2006_speed.ID8, motor_2006_angle.ID8),
};

M3508 motor_3508 =
{
    .ID1 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 1U, motor_3508_speed.ID1, motor_3508_angle.ID1),
    .ID2 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 2U, motor_3508_speed.ID2, motor_3508_angle.ID2),
    .ID3 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 3U, motor_3508_speed.ID3, motor_3508_angle.ID3),
    .ID4 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 4U, motor_3508_speed.ID4, motor_3508_angle.ID4),
    .ID5 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 5U, motor_3508_speed.ID5, motor_3508_angle.ID5),
    .ID6 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 6U, motor_3508_speed.ID6, motor_3508_angle.ID6),
    .ID7 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 7U, motor_3508_speed.ID7, motor_3508_angle.ID7),
    .ID8 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 8U, motor_3508_speed.ID8, motor_3508_angle.ID8),
};

M6020 motor_6020 =
{
    .ID1 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 1U, motor_6020_speed.ID1, motor_6020_angle.ID1),
    .ID2 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 2U, motor_6020_speed.ID2, motor_6020_angle.ID2),
    .ID3 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 3U, motor_6020_speed.ID3, motor_6020_angle.ID3),
    .ID4 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 4U, motor_6020_speed.ID4, motor_6020_angle.ID4),
    .ID5 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 5U, motor_6020_speed.ID5, motor_6020_angle.ID5),
    .ID6 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 6U, motor_6020_speed.ID6, motor_6020_angle.ID6),
    .ID7 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 7U, motor_6020_speed.ID7, motor_6020_angle.ID7),
};

typedef enum
{
    DJI_GROUP_200,
    DJI_GROUP_1FF,
    DJI_GROUP_2FF,
    DJI_GROUP_COUNT
} DJI_Send_Group_e;

static const uint32_t send_ids[DJI_GROUP_COUNT] =
{
    [DJI_GROUP_200] = DJI_SEND_ID_200,
    [DJI_GROUP_1FF] = DJI_SEND_ID_1FF,
    [DJI_GROUP_2FF] = DJI_SEND_ID_2FF
};

typedef struct
{
    uint32_t feedback_id;               //电机反馈标识符
    DJI_Send_Group_e group;             //电机所在的控制帧
    uint8_t send_slot;                  //电机在8字节报文中的位置
    float output_max;                   //对应电机输出范围
} DJI_Motor_Protocol_t;

typedef struct
{
    int16_t output[4];
    bool pending;                       //本周期至少有一台电机更新
} DJI_Send_Frame_t;

typedef struct
{
    DJI_Send_Frame_t frames[DJI_GROUP_COUNT];
    DJI_Motor_t *feedback_map[DJI_FEEDBACK_ID_MAX - DJI_FEEDBACK_ID_MIN + 1U];
} DJI_CAN_Data_t;

static DJI_CAN_Data_t motor_data[BSP_CAN_BUS_COUNT];
static bool cycle_active;

/*-----------------------------------------------------根据电机型号和ID选择CAN报文参数-----------------------------------------------------*/
static void DJI_Motor_Get_Protocol(const DJI_Motor_t *motor, DJI_Motor_Protocol_t *protocol)
{
    if ((motor->motor_type == DJI_MOTOR_M2006) || (motor->motor_type == DJI_MOTOR_M3508))
    {
        protocol->feedback_id = 0x200U + motor->motor_id;

        if (motor->motor_id <= 4U)
        {
            protocol->group     = DJI_GROUP_200;
            protocol->send_slot = motor->motor_id - 1U;
        }
        else
        {
            protocol->group     = DJI_GROUP_1FF;
            protocol->send_slot = motor->motor_id - 5U;
        }

        protocol->output_max = (motor->motor_type == DJI_MOTOR_M2006) ? M2006_OUTPUT_MAX : M3508_OUTPUT_MAX;
    }
    else
    {
        protocol->feedback_id = 0x204U + motor->motor_id;

        if (motor->motor_id <= 4U)
        {
            protocol->group     = DJI_GROUP_1FF;
            protocol->send_slot = motor->motor_id - 1U;
        }
        else
        {
            protocol->group     = DJI_GROUP_2FF;
            protocol->send_slot = motor->motor_id - 5U;
        }

        protocol->output_max = GM6020_OUTPUT_MAX;
    }
}

/*--------------------------------------------------------计算速度环或位置速度串级环----------------------------------------------------------*/
static int16_t DJI_Motor_Control_Calc(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode, float output_max)
{
    float output = 0.0f;

    if (control_mode == ANGLE_CONTROL)
    {
        float speed_set = PID_Calc(motor->angle_pid, (float)motor->target_ecd, (float)motor->total_ecd);

        output = PID_Calc(motor->speed_pid, speed_set, (float)motor->speed);
    }
    else if (control_mode == SPEED_CONTROL)
    {
        output = PID_Calc(motor->speed_pid, (float)motor->target_speed, (float)motor->speed);
    }

    if (output > output_max)
    {
        output = output_max;
    }
    else if (output < -output_max)
    {
        output = -output_max;
    }

    motor->current_out = (int16_t)output;

    return motor->current_out;
}

/*--------------------------------------------------------------发送一组电机数据--------------------------------------------------------------*/
static BSP_CAN_Status_e DJI_CAN_Send_Frame(BSP_CAN_Bus_e can_bus, uint32_t send_id, const int16_t output[4])
{
    BSP_CAN_Frame_t motor_tx_message = {0};

    motor_tx_message.id     = send_id;
    motor_tx_message.length = 8U;

    for (uint8_t slot = 0U; slot < 4U; slot++)
    {
        uint16_t value = (uint16_t)output[slot];

        motor_tx_message.data[slot * 2U]      = (uint8_t)(value >> 8);
        motor_tx_message.data[slot * 2U + 1U] = (uint8_t)value;
    }

    return BSP_CAN_Send(can_bus, &motor_tx_message);
}

/*-----------------------------------------------------------通用电机控制发送逻辑-----------------------------------------------------------*/
void DJI_CAN_Send_Motor(BSP_CAN_Bus_e can_bus, DJI_Motor_t *motor, DJI_Control_Mode_e control_mode)
{
    if (((unsigned int)can_bus >= BSP_CAN_BUS_COUNT) || (motor == NULL))
    {
        return;
    }

    DJI_Motor_Protocol_t protocol;
    DJI_CAN_Data_t *can_data = &motor_data[can_bus];

    DJI_Motor_Get_Protocol(motor, &protocol);
    DJI_Send_Frame_t *frame = &can_data->frames[protocol.group];

    if (cycle_active && !frame->pending)
    {
        /* 同组未更新的电机输出置零，避免带上上一周期的电流。 */
        memset(frame->output, 0, sizeof(frame->output));
    }
    frame->output[protocol.send_slot] = DJI_Motor_Control_Calc(motor, control_mode, protocol.output_max);
    can_data->feedback_map[protocol.feedback_id - DJI_FEEDBACK_ID_MIN] = motor;

    if (cycle_active)
    {
        frame->pending = true;
    }
    else
    {
        /* 初始化和独立调试仍可立即发送，包括建立反馈映射的零输出帧。 */
        (void)DJI_CAN_Send_Frame(can_bus, send_ids[protocol.group], frame->output);
    }
}

/*---------------------------------------------------------------周期发送---------------------------------------------------------------*/
void DJI_Motor_BeginCycle(void)
{
    cycle_active = true;
}

BSP_CAN_Status_e DJI_Motor_EndCycle(void)
{
    BSP_CAN_Status_e result = BSP_CAN_OK;

    for (uint8_t bus = 0U; bus < BSP_CAN_BUS_COUNT; bus++)
    {
        for (uint8_t group = 0U; group < DJI_GROUP_COUNT; group++)
        {
            DJI_Send_Frame_t *frame = &motor_data[bus].frames[group];
            if (!frame->pending)
            {
                continue;
            }

            /* 不阻塞其他组，也不在下一周期补发过时的指令。 */
            BSP_CAN_Status_e status = DJI_CAN_Send_Frame((BSP_CAN_Bus_e)bus, send_ids[group], frame->output);
            *frame = (DJI_Send_Frame_t){0};
            if ((status != BSP_CAN_OK) && (result == BSP_CAN_OK))
            {
                result = status;
            }
        }
    }
    cycle_active = false;
    return result;
}

/*---------------------------------------------------------------上层发送接口---------------------------------------------------------------*/
void CAN1_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode)
{
    DJI_CAN_Send_Motor(BSP_CAN_BUS_1, motor, control_mode);
}

void CAN2_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode)
{
    DJI_CAN_Send_Motor(BSP_CAN_BUS_2, motor, control_mode);
}

void CAN3_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode)
{
    DJI_CAN_Send_Motor(BSP_CAN_BUS_3, motor, control_mode);
}

/*-----------------------------------------------------------更新电机累计机械角度-----------------------------------------------------------*/
static void DJI_Motor_Total_Angle_Update(DJI_Motor_t *motor)
{
    int32_t delta;

    if (motor->first_receive == 0U)
    {
        motor->first_receive = 1U;
        motor->last_ecd      = motor->ecd;
        return;
    }

    delta = (int32_t)motor->ecd - motor->last_ecd;

    if (delta > 4096)
    {
        delta -= 8192;
    }
    else if (delta < -4096)
    {
        delta += 8192;
    }

    motor->total_ecd += delta;
    motor->last_ecd = motor->ecd;
}

/*--------------------------------------------------------------解析电机反馈数据--------------------------------------------------------------*/
static void DJI_Motor_Feedback_Update(DJI_Motor_t *motor, const uint8_t receive_data[8])
{
    motor->ecd     = ((uint16_t)receive_data[0] << 8) | receive_data[1];
    motor->speed   = (int16_t)(((uint16_t)receive_data[2] << 8) | receive_data[3]);
    motor->current = (int16_t)(((uint16_t)receive_data[4] << 8) | receive_data[5]);

    if (motor->motor_type == DJI_MOTOR_M2006)
    {
        motor->temperature = 0U;
        motor->error_code  = receive_data[7];
    }
    else
    {
        motor->temperature = receive_data[6];
        motor->error_code  = 0U;
    }

    DJI_Motor_Total_Angle_Update(motor);
    motor->feedback_count++;
}

/*------------------------------------------------------------接收并解析BSP CAN报文------------------------------------------------------------*/
static void DJI_Motor_CAN_RxCallback(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *receive_message)
{
    DJI_CAN_Data_t *can_data;
    DJI_Motor_t *motor;
    if ((receive_message == NULL) || (receive_message->length != 8U))
    {
        return;
    }

    if ((unsigned int)can_bus >= BSP_CAN_BUS_COUNT)
    {
        return;
    }
    can_data = &motor_data[can_bus];

    if ((receive_message->id < DJI_FEEDBACK_ID_MIN) || (receive_message->id > DJI_FEEDBACK_ID_MAX))
    {
        return;
    }

    motor = can_data->feedback_map[receive_message->id - DJI_FEEDBACK_ID_MIN];

    if (motor != NULL)
    {
        DJI_Motor_Feedback_Update(motor, receive_message->data);
    }
}

/*---------------------------------------------------------------DJI电机初始化---------------------------------------------------------------*/
BSP_CAN_Status_e DJI_Motor_InitBus(BSP_CAN_Bus_e bus)
{
    return BSP_CAN_RegisterRxCallback(bus, DJI_Motor_CAN_RxCallback);
}

void DJI_Motor_Init(void)
{
    (void)DJI_Motor_InitBus(BSP_CAN_BUS_1);
    (void)DJI_Motor_InitBus(BSP_CAN_BUS_2);
    (void)DJI_Motor_InitBus(BSP_CAN_BUS_3);
}
