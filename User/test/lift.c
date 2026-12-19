#include "lift.h"

#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"

static DJI_Motor_t *lift_motor;

/*---------------------------------------------------------------抬升初始化---------------------------------------------------------------*/
BSP_CAN_Status_e lift_init(void)
{
    static DJI_Motor_t *const motors[] =
    {
        &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
        &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
    };
    const uint32_t id = LIFT2_ID;

    lift_motor = NULL;
    if ((id >= 1U) && (id <= 8U))
    {
        lift_motor = motors[id - 1U];
        PID_Init(lift_motor->speed_pid, PID_SPEED,
                 10.0f, 0.0f, 0.5f, M3508_OUTPUT_MAX, 0.0f);
        PID_Init(lift_motor->angle_pid, PID_POSITION,
                 0.2f, 0.0f, 0.0f, 3000.0f, 0.0f);
        lift_motor->target_speed = 0;
    }

    if (LIFT1_ID == 0U)
    {
        return BSP_CAN_OK;
    }

    BSP_CAN_Status_e status = DM_Stop(LIFT_CAN, DM_Mode_MIT, LIFT1_ID);
    if (status != BSP_CAN_OK)
    {
        return status;
    }
    BSP_DelayMs(5U);

    status = DM_Set_Mode(LIFT_CAN, LIFT1_ID, DM_Mode_MIT);
    if (status != BSP_CAN_OK)
    {
        return status;
    }
    BSP_DelayMs(5U);

    status = CAN_Motor_DM_MIT(LIFT_CAN, LIFT1_ID, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    if (status != BSP_CAN_OK)
    {
        return status;
    }
    BSP_DelayMs(5U);

    return DM_Start(LIFT_CAN, DM_Mode_MIT, LIFT1_ID);
}

/*---------------------------------------------------------------一级抬升：DM4340---------------------------------------------------------------*/
void first_lift(float angle)
{
    if (LIFT1_ID == 0U)
    {
        return;
    }

    angle = LIFT1_ZERO + angle * LIFT1_DIR;
    (void)CAN_Motor_DM_MIT(LIFT_CAN, LIFT1_ID, angle, 0.0f, LIFT1_KP, LIFT1_KD, 0.0f);
}

/*---------------------------------------------------------------二级抬升：M3508---------------------------------------------------------------*/
void second_lift(float angle)
{
    if (lift_motor == NULL)
    {
        return;
    }

    /* 输出轴 rad 换算为转子累计编码值，一圈为 8192。 */
    float ecd = angle * LIFT2_DIR * LIFT2_RATIO * 8192.0f / 6.28318530718f;
    lift_motor->target_ecd = LIFT2_ZERO + (int32_t)ecd;

    /* 首次发送建立反馈映射，收到反馈后使用位置速度串级环。 */
    DJI_Control_Mode_e mode = ANGLE_CONTROL;
    if (lift_motor->first_receive == 0U)
    {
        mode = SPEED_CONTROL;
    }

    if (LIFT_CAN == BSP_CAN_BUS_1)
    {
        CAN1_Send_DJI_Motor(lift_motor, mode);
    }
    else if (LIFT_CAN == BSP_CAN_BUS_2)
    {
        CAN2_Send_DJI_Motor(lift_motor, mode);
    }
    else if (LIFT_CAN == BSP_CAN_BUS_3)
    {
        CAN3_Send_DJI_Motor(lift_motor, mode);
    }
}
