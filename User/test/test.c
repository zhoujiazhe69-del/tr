#include "test.h"

#include <math.h>

/* 调试器给定值。抬升角度相对各自零位，填有限值后该级才发送位置目标。 */
static volatile float test_lift1_angle_rad = NAN;
static volatile float test_lift2_angle_rad = NAN;

/* 夹爪输出轴速度，正数夹取，负数松开，0 停止。 */
static volatile float test_ground_speed_rad_s = 0.0f;
static volatile float test_sky_speed_rad_s = 0.0f;

static volatile BSP_CAN_Status_e test_lift_init_status = BSP_CAN_ERROR;
static volatile BSP_CAN_Status_e test_ground_init_status = BSP_CAN_ERROR;

/*---------------------------------------------------------------基础初始化---------------------------------------------------------------*/
void test_init(void)
{
    BSP_TimeInit();

    /* 先注册电机反馈解析，再启动当前板子的 CAN。 */
    DJI_Motor_Init();
    DM_Motor_Init();
    for (uint8_t bus = 0U; bus < board_config.can_bus_count; bus++)
    {
        if (BSP_CAN_Start((BSP_CAN_Bus_e)bus) != BSP_CAN_OK)
        {
            Error_Handler();
        }
    }

    /* 选择一项，与 test_run 中对应的测试调用配对启用。 */
    // test_lift_init_status = lift_init();
    // test_ground_init_status = ground_init();
    // sky_init();
    remote_sky_only_init();
}

/*---------------------------------------------------------------测试循环---------------------------------------------------------------*/
void test_run(void)
{
    // test_lift();
    // test_ground_grip();
    // test_sky_grip();
    remote_run();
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
