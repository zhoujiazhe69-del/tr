#include "test.h"

#include <math.h>

#if defined(HC04_TUNING)
#include "hc04.h"
#endif

#if defined(ARM_BOX_AUTO_TEST)
#include "arm_linkage.h"

#define BOX_LATCH_TARGET_ECD    (-35695)  // 实测扣箱行程的三分之二，转子计数
#define BOX_LATCH_TOLERANCE_ECD 256U      // 扣箱位置容差，转子计数
#define BOX_PREP_RAD            2.55f     // 一级抬升取箱准备位置，rad
#define BOX_LIFT_TOLERANCE_RAD  0.2f      // 一级抬升准备位置容差，rad

static Arm_Box_State_e auto_box_state;
#endif

/* 调试器给定值。抬升角度相对各自零位，填有限值后该级才发送位置目标。 */
static volatile float test_lift1_angle_rad = NAN;
static volatile float test_lift2_angle_rad = NAN;

/* 夹爪输出轴速度，正数夹取，负数松开，0 停止。 */
static volatile float test_ground_speed_rad_s = 0.0f;
static volatile float test_sky_speed_rad_s    = 0.0f;

static volatile BSP_CAN_Status_e test_lift_init_status   = BSP_CAN_ERROR;
static volatile BSP_CAN_Status_e test_ground_init_status = BSP_CAN_ERROR;
static volatile uint32_t dji_tx_failed_cycles;  // 至少一组 DJI 控制帧未能发送的周期数

/*---------------------------------------------------------------基础初始化---------------------------------------------------------------*/
void test_init(void)
{
    BSP_TimeInit();

#if defined(HC04_TUNING)
    if (hc04_init() != BSP_OK)
    {
        Error_Handler();
    }
#else
    /* 两路反馈都注册成功后再启动 CAN，避免另一种电机协议参与解析。 */
    if ((DJI_Motor_InitBus(MOTOR_DJI_CAN) != BSP_CAN_OK) ||
        (DM_Motor_InitBus(MOTOR_DM_CAN) != BSP_CAN_OK))
    {
        Error_Handler();
        return;
    }

    if ((BSP_CAN_Start(MOTOR_DJI_CAN) != BSP_CAN_OK) ||
        (BSP_CAN_Start(MOTOR_DM_CAN) != BSP_CAN_OK))
    {
        Error_Handler();
        return;
    }

#if defined(ARM_BOX_AUTO_TEST)
    /* 初始化发送失败由夹爪和抬升的周期函数续发。 */
    (void)ground_init();
    (void)lift_init();
    arm_box_reset();
    auto_box_state = ARM_BOX_IDLE;
#elif defined(ARM_REMOTE_TEST)
    remote_arm_init();
#else
    /* 选择一项，与 test_run 中对应的测试调用配对启用。 */
    // test_lift_init_status = lift_init();
    // test_ground_init_status = ground_init();
    // sky_init();
    remote_init();
#endif
#endif
}

#if defined(ARM_BOX_AUTO_TEST)
/* ---------------- 大地上电夹箱 ---------------- */
static void auto_box_run(void)
{
    const bool lift_at_pickup = first_lift_at_target(BOX_PREP_RAD, BOX_LIFT_TOLERANCE_RAD);
    if ((auto_box_state == ARM_BOX_IDLE) && lift_at_pickup && arm_box_pick_start())
    {
        auto_box_state = ARM_BOX_CLOSING;
    }

    bool latch_ready = false;
    if ((auto_box_state == ARM_BOX_IDLE) || (auto_box_state == ARM_BOX_OPEN_EMPTY))
    {
        second_lift_stop();
    }
    else
    {
        latch_ready = second_lift_position_ecd(BOX_LATCH_TARGET_ECD, BOX_LATCH_TOLERANCE_ECD);
    }

    auto_box_state = arm_box_run_with_lift_ready(lift_at_pickup && latch_ready);
    if (auto_box_state != ARM_BOX_LIFTING)
    {
        first_lift(BOX_PREP_RAD);
    }
}
#endif

/*---------------------------------------------------------------测试循环---------------------------------------------------------------*/
void test_run(void)
{
    DJI_Motor_BeginCycle();

#if defined(HC04_TUNING)
    hc04_run();
#elif defined(ARM_BOX_AUTO_TEST)
    auto_box_run();
#else
    // test_lift();
    // test_ground_grip();
    // test_sky_grip();
    remote_run();
#endif

    if (DJI_Motor_EndCycle() != BSP_CAN_OK)
    {
        dji_tx_failed_cycles++;
    }
}

/*---------------------------------------------------------------两级抬升测试---------------------------------------------------------------*/
void test_lift(void)
{
    if (test_lift_init_status != BSP_CAN_OK)
    {
        return;
    }

    float lift1_angle = test_lift1_angle_rad;
    float lift2_angle = test_lift2_angle_rad;
    if (isfinite(lift1_angle))
    {
        first_lift(lift1_angle);
    }

    if (isfinite(lift2_angle))
    {
        second_lift(lift2_angle);
    }
}

/*---------------------------------------------------------------大地夹爪测试---------------------------------------------------------------*/
void test_ground_grip(void)
{
    if (test_ground_init_status == BSP_CAN_OK)
    {
        ground_grip(test_ground_speed_rad_s);
    }
}

/*---------------------------------------------------------------天空夹爪测试---------------------------------------------------------------*/
void test_sky_grip(void)
{
    sky_grip(test_sky_speed_rad_s);
}
