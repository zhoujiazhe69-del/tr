#include "arm_dm.h"

#include "bsp_time.h"

#define ARM_DM_CONFIG_MS       5U
#define ARM_DM_QUERY_DELAY_MS  20U
#define ARM_DM_ENABLE_RETRY_MS 100U

enum
{
    ARM_DM_CONFIG,
    ARM_DM_MODE,
    ARM_DM_PROTECTION,
    ARM_DM_NEUTRAL,
    ARM_DM_ENABLE,
    ARM_DM_READY
};

static void arm_dm_step(Arm_Dm_t *dm)
{
    switch (dm->step)
    {
        case ARM_DM_CONFIG:
            dm->status = DM_Motor_Set_Config(dm->bus, dm->id, dm->range);
            if (dm->status == BSP_CAN_OK)
            {
                dm->status = DM_Stop(dm->bus, DM_Mode_MIT, dm->id);
            }
            break;
        case ARM_DM_MODE:
            dm->status = DM_Set_Mode(dm->bus, dm->id, DM_Mode_MIT);
            break;
        case ARM_DM_PROTECTION:
            dm->status = dm->set_protection(dm->bus, dm->id);
            break;
        case ARM_DM_NEUTRAL:
            dm->status = CAN_Motor_DM_MIT(dm->bus, dm->id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            break;
        case ARM_DM_ENABLE:
            dm->status            = DM_Start(dm->bus, DM_Mode_MIT, dm->id);
            dm->query_feedback_id = true;
            break;
    }
    dm->sent_ms = BSP_GetTickMs();
    if (dm->status == BSP_CAN_OK)
    {
        dm->step++;
        if ((dm->step == ARM_DM_PROTECTION) && (dm->set_protection == NULL))
        {
            dm->step = ARM_DM_NEUTRAL;
        }
    }
}

BSP_CAN_Status_e arm_dm_init(Arm_Dm_t *dm)
{
    dm->step              = ARM_DM_CONFIG;
    dm->status            = BSP_CAN_OK;
    dm->query_feedback_id = false;
    if (dm->id == 0U)
    {
        return BSP_CAN_OK;
    }
    while (dm->step != ARM_DM_READY)
    {
        arm_dm_step(dm);
        if (dm->status != BSP_CAN_OK)
        {
            break;
        }
        if (dm->step != ARM_DM_READY)
        {
            BSP_DelayMs(ARM_DM_CONFIG_MS);
        }
    }
    return dm->status;
}

bool arm_dm_prepare(Arm_Dm_t *dm)
{
    if (dm->id == 0U)
    {
        return false;
    }
    if (dm->step == ARM_DM_READY)
    {
        return true;
    }
    if (BSP_GetTickMs() - dm->sent_ms >= ARM_DM_CONFIG_MS)
    {
        arm_dm_step(dm);
    }
    return false;
}

bool arm_dm_enabled(Arm_Dm_t *dm, DM_Motor_msg *feedback)
{
    if (!arm_dm_prepare(dm))
    {
        return false;
    }
    const bool received = DM_Motor_Get_Feedback(dm->bus, dm->id, feedback);
    const uint32_t now  = BSP_GetTickMs();
    const bool fresh    = received && (now - feedback->rx_ms < ARM_DM_FEEDBACK_MS);
    if (fresh && (feedback->ERR == 1U))
    {
        return true;
    }
    /* 迟上电或失能时补发使能。电机报告故障后，等待其恢复。 */
    if ((!received || (feedback->ERR <= 1U)) && (now - dm->sent_ms >= ARM_DM_ENABLE_RETRY_MS))
    {
        dm->status = DM_Start(dm->bus, DM_Mode_MIT, dm->id);
        if (dm->status == BSP_CAN_OK)
        {
            dm->sent_ms           = now;
            dm->query_feedback_id = true;
        }
    }
    else if (!fresh && dm->query_feedback_id && (now - dm->sent_ms >= ARM_DM_QUERY_DELAY_MS))
    {
        dm->status            = CAN_Motor_DM_Read_Reg(dm->bus, dm->id, DM_REG_MST_ID);
        dm->query_feedback_id = (dm->status != BSP_CAN_OK);
    }
    else
    {
        dm->status = CAN_Motor_DM_MIT(dm->bus, dm->id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    return false;
}

void arm_dm_standby(Arm_Dm_t *dm)
{
    DM_Motor_msg feedback;
    if (arm_dm_enabled(dm, &feedback))
    {
        dm->status = CAN_Motor_DM_MIT(dm->bus, dm->id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
}
