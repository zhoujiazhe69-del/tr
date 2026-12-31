#include "ground_pickup.h"

#include "Arm_control.h"
#include "arm_linkage.h"
#include "bsp_time.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "lift.h"
#include "motor_can.h"

#define BOX_PREP_RAD           2.4f   // 一级抬升取箱准备位置，rad
#define BOX_LIFT_TOLERANCE_RAD 0.2f   // 一级抬升准备位置容差，rad
#define BOX_HIGH_TOLERANCE_RAD 0.05f  // 搬上到位容差，rad
#define BOX_OPEN_TOLERANCE_RAD 0.05f  // 夹爪张开到位容差，rad

static Arm_Box_State_e auto_box_state;

static volatile uint32_t dji_tx_failed_cycles;  // 至少一组 DJI 控制帧未能发送的周期数

BSP_CAN_Status_e ground_pickup_init(void)
{
    BSP_TimeInit();

    /* 先注册反馈，再启动对应总线。 */
    BSP_CAN_Status_e status = DJI_Motor_InitBus(MOTOR_DJI_CAN);
    if (status == BSP_CAN_OK)
    {
        status = DM_Motor_InitBus(MOTOR_DM_CAN);
    }
    if (status == BSP_CAN_OK)
    {
        status = BSP_CAN_Start(MOTOR_DJI_CAN);
    }
    if (status == BSP_CAN_OK)
    {
        status = BSP_CAN_Start(MOTOR_DM_CAN);
    }
    if (status != BSP_CAN_OK)
    {
        return status;
    }

    /* 电机配置忙时由各自的周期函数续发。 */
    (void)ground_init();
    (void)lift_init();
    arm_box_reset();
    auto_box_state = ARM_BOX_IDLE;
    return BSP_CAN_OK;
}

static void ground_lift_run(void)
{
    const bool lift_at_pickup = first_lift_at_target(BOX_PREP_RAD, BOX_LIFT_TOLERANCE_RAD);
    if ((auto_box_state == ARM_BOX_IDLE) && lift_at_pickup && arm_box_pick_start())
    {
        auto_box_state = ARM_BOX_CLOSING;
    }

    auto_box_state = arm_box_run_with_lift_ready(lift_at_pickup);
    if ((auto_box_state == ARM_BOX_IDLE) || (auto_box_state == ARM_BOX_CLOSING) ||
        (auto_box_state == ARM_BOX_WAIT_LIFT) || (auto_box_state == ARM_BOX_OPEN_EMPTY))
    {
        first_lift(BOX_PREP_RAD);
    }

    if ((auto_box_state == ARM_BOX_LIFTING) &&
        first_lift_at_target(LIFT1_HIGH_RAD, BOX_HIGH_TOLERANCE_RAD))
    {
        (void)ground_putdown_start();
    }
}

static void ground_putdown_run(void)
{
    auto_box_state = arm_box_run();
}

void ground_pickup_run(void)
{
    DJI_Motor_BeginCycle();
    second_lift_stop();

    if ((auto_box_state == ARM_BOX_LOWERING) || (auto_box_state == ARM_BOX_OPEN_PLACED))
    {
        ground_putdown_run();
    }
    else
    {
        ground_lift_run();
    }

    if (((auto_box_state == ARM_BOX_OPEN_PLACED) || (auto_box_state == ARM_BOX_OPEN_EMPTY)) &&
        grip_dm_at_target(GROUND_ZERO, BOX_OPEN_TOLERANCE_RAD))
    {
        arm_box_reset();
        auto_box_state = ARM_BOX_IDLE;
    }

    if (DJI_Motor_EndCycle() != BSP_CAN_OK)
    {
        dji_tx_failed_cycles++;
    }
}

bool ground_putdown_start(void)
{
    if (!arm_box_place_start_at(BOX_PREP_RAD))
    {
        return false;
    }

    auto_box_state = ARM_BOX_LOWERING;
    return true;
}
