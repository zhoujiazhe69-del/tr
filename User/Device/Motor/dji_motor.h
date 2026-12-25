#ifndef _DJI_MOTOR_H
#define _DJI_MOTOR_H

#include <stdint.h>
#include <stddef.h>
#include "bsp_can.h"
#include "pid.h"

#define M2006_OUTPUT_MAX                10000.0f                //M2006最大驱动电流
#define M3508_OUTPUT_MAX                16384.0f                //M3508最大驱动电流
#define GM6020_OUTPUT_MAX               25000.0f                //GM6020最大驱动电压

typedef enum
{
    DJI_MOTOR_M2006 = 0U,
    DJI_MOTOR_M3508,
    DJI_MOTOR_GM6020
} DJI_Motor_Type_e;

typedef enum
{
    SPEED_CONTROL = 0U,
    ANGLE_CONTROL,
    ZERO_OUTPUT                        //发送零输出，仍建立反馈映射
} DJI_Control_Mode_e;

/*---------------------------------------------------------------DJI电机统一结构体---------------------------------------------------------------*/
typedef struct
{
    DJI_Motor_Type_e motor_type;        //电机型号
    uint8_t motor_id;                   //电机逻辑ID

    uint16_t ecd;                       //当前机械角度，范围0~8191
    uint16_t last_ecd;                  //上一次机械角度
    int32_t total_ecd;                  //累计机械角度
    int16_t speed;                      //反馈转速
    int16_t current;                    //反馈电流或转矩电流
    uint8_t temperature;                //电机温度
    uint8_t error_code;                 //M2006错误码
    uint8_t first_receive;              //首次接收标志
    uint32_t feedback_count;             //已解析的反馈帧数，用于判断反馈是否更新

    int16_t target_speed;               //目标转速
    int32_t target_ecd;                 //目标累计角度
    int16_t current_out;                //最终发送输出

    PID_t *speed_pid;                   //对应电机的速度环PID
    PID_t *angle_pid;                   //对应电机的位置环PID
} DJI_Motor_t;

typedef struct
{
    DJI_Motor_t ID1;
    DJI_Motor_t ID2;
    DJI_Motor_t ID3;
    DJI_Motor_t ID4;
    DJI_Motor_t ID5;
    DJI_Motor_t ID6;
    DJI_Motor_t ID7;
    DJI_Motor_t ID8;
} M2006;

typedef struct
{
    DJI_Motor_t ID1;
    DJI_Motor_t ID2;
    DJI_Motor_t ID3;
    DJI_Motor_t ID4;
    DJI_Motor_t ID5;
    DJI_Motor_t ID6;
    DJI_Motor_t ID7;
    DJI_Motor_t ID8;
} M3508;

typedef struct
{
    DJI_Motor_t ID1;
    DJI_Motor_t ID2;
    DJI_Motor_t ID3;
    DJI_Motor_t ID4;
    DJI_Motor_t ID5;
    DJI_Motor_t ID6;
    DJI_Motor_t ID7;
} M6020;

extern M2006 motor_2006;
extern M3508 motor_3508;
extern M6020 motor_6020;

/*---------------------------------------------------------------DJI电机接口---------------------------------------------------------------*/
/* 启动 CAN 前注册指定总线的反馈，保留原多总线初始化接口。 */
BSP_CAN_Status_e DJI_Motor_InitBus(BSP_CAN_Bus_e bus);
void DJI_Motor_Init(void);

/* 由同一控制循环成对调用，不嵌套。周期内计算并缓存各电机输出，
 * 周期末每路 CAN 的每个已更新组发送一次，同组未更新槽位置零。周期外仍立即发送。
 * EndCycle 返回首个发送错误，失败帧不跨周期重发。 */
void DJI_Motor_BeginCycle(void);
BSP_CAN_Status_e DJI_Motor_EndCycle(void);

/* 按配置的总线发送，motor 取自上面三组电机对象。 */
void DJI_CAN_Send_Motor(BSP_CAN_Bus_e can_bus, DJI_Motor_t *motor, DJI_Control_Mode_e control_mode);

/* 保留按 CAN 端口调用的接口。 */
void CAN1_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode);
void CAN2_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode);
void CAN3_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode);

#endif
