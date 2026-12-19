#ifndef APP_TEST_H
#define APP_TEST_H

/* 上板测试共用头文件；具体测试逻辑按模块放在本目录的对应文件中。 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* 所选板子的 HAL 定义与公共 BSP 接口。 */
#include "main.h"
#include "board_config.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include "bsp_spi.h"
#include "bsp_usb.h"
#include "bsp_time.h"

/* 算法和设备模块。 */
#include "pid.h"
#include "qmath.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "remote_revice.h"
#include "bmi088.h"
#include "imu_attitude.h"
#include "usb_debug.h"
#include "chassis_control.h"

/* 夹爪、抬升和遥控调试接口。 */
#include "Arm_control.h"
#include "lift.h"
#include "remote.h"

/* 使用任务运行测试时需要的接口。 */
#include "FreeRTOS.h"
#include "task.h"

/* 板级 main 在外设初始化后调用 test_init，并按此周期调用 test_run。 */
#define TEST_RUN_PERIOD_MS 2U

/* test_init 已包含电机反馈注册和板上 CAN 的启动。被测模块在 test.c 中选择。 */
void test_init(void);
void test_run(void);

/* 选定测试并初始化对应模块后，按 TEST_RUN_PERIOD_MS 周期调用。 */
void test_lift(void);
void test_ground_grip(void);
void test_sky_grip(void);

#endif /* APP_TEST_H */
