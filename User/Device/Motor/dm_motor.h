#ifndef _DM_MOTOR_H
#define _DM_MOTOR_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "bsp_can.h"

#define DMReturn_ID                  0x00U     //DM电机返回标识符，通过反馈帧中的电机ID判断是哪一个电机

#define DM4340p1_ID                  0x01U     //自定义电机ID，与上位机设置一致
#define DM10010L_ID                  0x02U
#define DM4340p2_ID                  0x03U
#define DM4310_ID                    0x04U

#define DM_Mode_MIT                  1U        //MIT模式，位置速度电流环
#define DM_Mode_Pos_Speed            2U        //位置速度模式
#define DM_Mode_Speed                3U        //速度模式
#define DM_Mode_Pos_Speed_Current    4U        //位置速度电流模式

#define DM_REG_OT_VALUE              2U        //过温保护值
#define DM_REG_OC_VALUE              3U        //过流保护值
#define DM_REG_ACC                   4U        //加速度
#define DM_REG_DEC                   5U        //减速度
#define DM_REG_MAX_SPD               6U        //最大速度
#define DM_REG_MST_ID                7U        //反馈帧 CAN ID
#define DM_REG_TIMEOUT               9U        //超时时间
#define DM_REG_CTRL_MODE             10U       //控制模式

/* MIT 通信量程集中在 dm_motor.c，控制层不再传编码上下限。 */
typedef struct
{
    float p_max;                       //位置映射范围 ±p_max，rad
    float v_max;                       //速度映射范围 ±v_max，rad/s
    float t_max;                       //扭矩映射范围 ±t_max，N·m
} DM_MIT_Config_t;

/*---------------------------------------------------------------DM电机反馈数据---------------------------------------------------------------*/
typedef struct
{
    int16_t position;
    int16_t speed;
    uint16_t torque;
    uint8_t T_Mos;
    uint8_t T_Rotor;
    uint8_t ID;
    uint8_t ERR;
    float position_rad;                //按同一 MIT 配置解码的输出轴位置
    float speed_rad_s;                 //输出轴速度
    float torque_nm;                   //输出轴扭矩
    BSP_CAN_Bus_e can_bus;             //本帧实际接收总线
    uint32_t rx_ms;                    //本帧到达时间，ms
    bool received;
} DM_Motor_msg;

typedef struct
{
    DM_Motor_msg DM4340p1_ID1;
    DM_Motor_msg DM10010L_ID2;
    DM_Motor_msg DM4340p2_ID3;
    DM_Motor_msg DM4310_ID4;
} DM_Motor;

extern DM_Motor dm_motor;

/*---------------------------------------------------------------DM电机接口---------------------------------------------------------------*/
/* 启动 CAN 前注册指定总线的反馈，保留原多总线初始化接口。 */
BSP_CAN_Status_e DM_Motor_InitBus(BSP_CAN_Bus_e bus);
void DM_Motor_Init(void);
const DM_MIT_Config_t *DM_Motor_Get_Config(uint32_t motor_id);
/* 初始化时为指定 CAN/ID 选择通信量程，发送和反馈共用。config 需静态存储，NULL 恢复默认量程。 */
BSP_CAN_Status_e DM_Motor_Set_Config(BSP_CAN_Bus_e can_bus, uint32_t motor_id, const DM_MIT_Config_t *config);
/* 复制缓存的同一帧反馈；支持任务或裸机调用，false 表示该总线尚无对应反馈。
 * 不主动请求新反馈、不判断在线超时；同一 ID 不同时用于多条总线。 */
bool DM_Motor_Get_Feedback(BSP_CAN_Bus_e can_bus, uint32_t motor_id, DM_Motor_msg *feedback);

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);
/* p_des：rad；v_des：rad/s；kp/kd：MIT 增益；t_ff：N·m。返回实际 CAN 发送状态。 */
BSP_CAN_Status_e CAN_Motor_DM_MIT(BSP_CAN_Bus_e can_bus, uint32_t ID,
                               float p_des, float v_des, float kp, float kd, float t_ff);
BSP_CAN_Status_e CAN_Motor_DM_Speed(BSP_CAN_Bus_e can_bus, uint32_t id, float speed_rad_s);
void CAN_Motor_DM_Pos_Speed(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des);
void CAN_Motor_DM_Pos_Speed_Current(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des, float i_des);

/* 请求读寄存器，应答由 CAN 接收回调处理。 */
BSP_CAN_Status_e CAN_Motor_DM_Read_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid);
BSP_CAN_Status_e CAN_Motor_DM_Write_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value);
void CAN_Motor_DM_Save_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id);
void CAN_Motor_DM_Write_Reg_Float(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, float value);
BSP_CAN_Status_e CAN_Motor_DM_Write_Reg_Uint32(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value);
void CAN_Motor_DM_Feedback_Update(BSP_CAN_Bus_e can_bus, DM_Motor *motor_data, const uint8_t *rx_data);

BSP_CAN_Status_e DM_Set_Mode(BSP_CAN_Bus_e can_bus, uint32_t id, uint8_t mode);
void DM_Set_AccDec(BSP_CAN_Bus_e can_bus, uint32_t id, float acc, float dec);
void DM_Set_MaxSpeed(BSP_CAN_Bus_e can_bus, uint32_t id, float max_speed);
void DM_Set_Timeout(BSP_CAN_Bus_e can_bus, uint32_t id, uint32_t timeout);
void DM_Set_CurrentLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float oc_value);
void DM_Set_TempLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float temp_limit);
void DM_Save_Params(BSP_CAN_Bus_e can_bus, uint32_t id);

BSP_CAN_Status_e CAN_Motor_DM_Commom_Cmd(BSP_CAN_Bus_e can_bus, uint32_t ID, const uint8_t *cmd);
BSP_CAN_Status_e DM_Start(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);
BSP_CAN_Status_e DM_Stop(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);
void DM_Save_Zone(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);
void DM_Clear_Error(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);

#endif
