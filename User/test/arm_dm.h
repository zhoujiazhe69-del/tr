#ifndef ARM_DM_H
#define ARM_DM_H

#include "dm_motor.h"

#define ARM_DM_FEEDBACK_MS 100U  // 使能反馈有效时间，ms

typedef struct
{
    BSP_CAN_Bus_e bus;
    uint32_t id;
    const DM_MIT_Config_t *range;
    BSP_CAN_Status_e (*set_protection)(BSP_CAN_Bus_e bus, uint32_t id);
    unsigned int step;
    uint32_t sent_ms;
    bool query_feedback_id;
    BSP_CAN_Status_e status;
} Arm_Dm_t;

/* 上电时配置并使能。发送失败时保留步骤，供周期函数继续。 */
BSP_CAN_Status_e arm_dm_init(Arm_Dm_t *dm);
/* 配置完成返回 true。重试时每次至多发一帧，不阻塞其他机构。 */
bool arm_dm_prepare(Arm_Dm_t *dm);
/* 有新鲜的使能反馈时返回 true，否则维持通信或重试使能。 */
bool arm_dm_enabled(Arm_Dm_t *dm, DM_Motor_msg *feedback);
/* 等待遥控时保持使能，MIT 速度、增益与前馈均为零。 */
void arm_dm_standby(Arm_Dm_t *dm);

#endif
