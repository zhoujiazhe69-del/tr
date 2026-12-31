#include "test.h"

#include <math.h>

#if defined(HC04_TUNING)
#include "hc04.h"
#endif

#if defined(ARM_BOX_AUTO_TEST)
#include "ground_pickup.h"
#endif

#if defined(ARM_SKY_BARE_TEST)
#include "arm_linkage.h"
#endif

/* 调试器给定值。抬升角度相对各自零位，填有限值后该级才发送位置目标。 */
static volatile float test_lift1_angle_rad = NAN;
static volatile float test_lift2_angle_rad = NAN;

/* 夹爪输出轴速度，正数夹取，负数松开，0 停止。 */
static volatile float test_ground_speed_rad_s = 0.0f;
static volatile float test_sky_speed_rad_s    = 0.0f;

static volatile BSP_CAN_Status_e test_lift_init_status   = BSP_CAN_ERROR;
static volatile BSP_CAN_Status_e test_ground_init_status = BSP_CAN_ERROR;
#if !defined(ARM_BOX_AUTO_TEST)
static volatile uint32_t dji_tx_failed_cycles;  // 至少一组 DJI 控制帧未能发送的周期数
#endif

#if defined(ARM_SKY_BARE_TEST)
#define TEST_SKY_AUTO_FLIP_STEPS 1  // 上电测试的翻转步数，每步 90°，带正负方向

static volatile Arm_Sky_State_e test_sky_state;  // 当前联动阶段

static void test_sky_pick_init(void)
{
    arm_sky_pick_init();
    (void)arm_sky_flip_add(TEST_SKY_AUTO_FLIP_STEPS);
    (void)arm_sky_pick_start();
}

#endif

/*---------------------------------------------------------------基础初始化---------------------------------------------------------------*/
void test_init(void)
{
#if defined(ARM_BOX_AUTO_TEST)
    if (ground_pickup_init() != BSP_CAN_OK)
    {
        Error_Handler();
    }
#else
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

#if defined(ARM_SKY_BARE_TEST)
    test_sky_pick_init();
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
#endif
}

/*---------------------------------------------------------------测试循环---------------------------------------------------------------*/
void test_run(void)
{
#if defined(ARM_BOX_AUTO_TEST)
    ground_pickup_run();
#else
    DJI_Motor_BeginCycle();

#if defined(HC04_TUNING)
    hc04_run();
#elif defined(ARM_SKY_BARE_TEST)
    test_sky_state = arm_sky_pick_run();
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
#endif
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
