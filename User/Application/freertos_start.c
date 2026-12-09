#include "freertos_start.h"
#include "remote_revice.h"

#define START_TASK_STACK       256U
#define START_TASK_PRIORITY    1U
TaskHandle_t start_task_handle;
static void StartTask(void *pvParameters);


#define REMOTE_TASK_STACK      256U
#define REMOTE_TASK_PRIORITY   4U
#define REMOTE_TASK_PERIOD_MS  2U
TaskHandle_t remote_task_handle;
static void RemoteTask(void *pvParameters);


#define IMU_TASK_STACK         512U
#define IMU_TASK_PRIORITY      6U
#define IMU_TASK_PERIOD_MS     1U
TaskHandle_t imu_task_handle;
static void ImuTask(void *pvParameters);


#define CHASSIS_TASK_STACK     512U
#define CHASSIS_TASK_PRIORITY  5U
#define CHASSIS_TASK_PERIOD_MS 1U
TaskHandle_t chassis_task_handle;
static void ChassisTask(void *pvParameters);


#define ARM_TASK_STACK         512U
#define ARM_TASK_PRIORITY      4U
#define ARM_TASK_PERIOD_MS     5U
TaskHandle_t arm_task_handle;
static void ArmTask(void *pvParameters);


#define MOTOR_TX_TASK_STACK       512U
#define MOTOR_TX_TASK_PRIORITY    7U
#define MOTOR_TX_TASK_PERIOD_MS   1U
TaskHandle_t motor_tx_task_handle;
static void MotorTxTask(void *pvParameters);


#define DEBUG_TASK_STACK       768U
#define DEBUG_TASK_PRIORITY    1U
#define DEBUG_TASK_PERIOD_MS   50U
TaskHandle_t debug_task_handle;
static void DebugTask(void *pvParameters);

/* FreeRTOS entry point, called after HAL and device initialization. */
void freertos_start(void)
{
    (void)xTaskCreate(StartTask,
                      "StartTask",
                      (configSTACK_DEPTH_TYPE)START_TASK_STACK,
                      NULL,
                      (UBaseType_t)START_TASK_PRIORITY,
                      &start_task_handle);

    vTaskStartScheduler();
}

/* Creates all application tasks once, then releases its own resources. */
static void StartTask(void *pvParameters)
{
    (void)pvParameters;

    (void)xTaskCreate(RemoteTask,
                      "RemoteTask",
                      (configSTACK_DEPTH_TYPE)REMOTE_TASK_STACK,
                      NULL,
                      (UBaseType_t)REMOTE_TASK_PRIORITY,
                      &remote_task_handle);

    (void)xTaskCreate(ImuTask,
                      "ImuTask",
                      (configSTACK_DEPTH_TYPE)IMU_TASK_STACK,
                      NULL,
                      (UBaseType_t)IMU_TASK_PRIORITY,
                      &imu_task_handle);

    (void)xTaskCreate(ChassisTask,
                      "ChassisTask",
                      (configSTACK_DEPTH_TYPE)CHASSIS_TASK_STACK,
                      NULL,
                      (UBaseType_t)CHASSIS_TASK_PRIORITY,
                      &chassis_task_handle);

    (void)xTaskCreate(ArmTask,
                      "ArmTask",
                      (configSTACK_DEPTH_TYPE)ARM_TASK_STACK,
                      NULL,
                      (UBaseType_t)ARM_TASK_PRIORITY,
                      &arm_task_handle);

    (void)xTaskCreate(MotorTxTask,
                      "MotorTxTask",
                      (configSTACK_DEPTH_TYPE)MOTOR_TX_TASK_STACK,
                      NULL,
                      (UBaseType_t)MOTOR_TX_TASK_PRIORITY,
                      &motor_tx_task_handle);

    (void)xTaskCreate(DebugTask,
                      "DebugTask",
                      (configSTACK_DEPTH_TYPE)DEBUG_TASK_STACK,
                      NULL,
                      (UBaseType_t)DEBUG_TASK_PRIORITY,
                      &debug_task_handle);

    vTaskDelete(NULL);
}


static void RemoteTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        RC_Receive();
        vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(REMOTE_TASK_PERIOD_MS));
    }
}


static void ImuTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(IMU_TASK_PERIOD_MS));
    }
}


static void ChassisTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(CHASSIS_TASK_PERIOD_MS));
    }
}


static void ArmTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(ARM_TASK_PERIOD_MS));
    }
}


static void MotorTxTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(MOTOR_TX_TASK_PERIOD_MS));
    }
}


static void DebugTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(DEBUG_TASK_PERIOD_MS));
    }
}

void xPortSysTickHandler(void);

void SysTick_Handler(void)
{
    HAL_IncTick();

    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        xPortSysTickHandler();
    }
}

/* Stop in a debugger-friendly state when a task overflows its stack. */
void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;

    taskDISABLE_INTERRUPTS();

    for (;;)
    {
    }
}
