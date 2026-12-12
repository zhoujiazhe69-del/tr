#include "wheel_test.h"
#include "main.h"
#include "dji_motor.h"
#include "vofa.h"
#include <stdio.h>

// 1 = 逐轮数据走 VOFA+ 波形（无线 USART1），0 = 走 printf 文本
#define WHEEL_TEST_VOFA 1U

#if WHEEL_TEST_VOFA
#define WHEEL_TEST_LOG(...) ((void)0)
#else
#define WHEEL_TEST_LOG(...) printf(__VA_ARGS__)
#endif

// 按 LF、RF、LB、RB 顺序填四个电调 ID，0 表示还没填
static const uint8_t wheel_test_id[4] = {0U, 0U, 0U, 0U};

// 正转和反转各保持的节拍数，每拍 10 ms
#define WHEEL_TEST_TICKS 150U

static DJI_Motor_t *Wheel_Test_Get_Motor(uint8_t motor_id)
{
    switch (motor_id)
    {
        case 1U: return &motor_3508.ID1;
        case 2U: return &motor_3508.ID2;
        case 3U: return &motor_3508.ID3;
        case 4U: return &motor_3508.ID4;
        case 5U: return &motor_3508.ID5;
        case 6U: return &motor_3508.ID6;
        case 7U: return &motor_3508.ID7;
        case 8U: return &motor_3508.ID8;
        default: return NULL;
    }
}

// 保持一个目标转速并持续发送，结束后打印反馈用于核对 ID 和编码器方向
static void Wheel_Test_Hold(DJI_Motor_t *motor, int16_t target, uint32_t ticks, const char *stage)
{
    uint32_t tick;

    motor->target_speed = target;

    for (tick = 0U; tick < ticks; tick++)
    {
        CAN1_Send_DJI_Motor(motor, SPEED_CONTROL);
#if WHEEL_TEST_VOFA
        Vofa_Send3((float)target, (float)motor->speed, (float)motor->current);
#endif
        HAL_Delay(10U);
    }

#if WHEEL_TEST_VOFA
    (void)stage;
#else
    printf("  %s target=%d speed=%d current=%d\r\n",
           stage, target, motor->speed, motor->current);
#endif
}

void Wheel_Test_Run(void)
{
    uint8_t index;

    // 无线调参走 USART1；用 USB 时改成 VOFA_TRANSPORT_USB
    Vofa_SetTransport(VOFA_TRANSPORT_UART1);

    WHEEL_TEST_LOG("\r\n===== wheel test start =====\r\n");

    for (index = 0U; index < 4U; index++)
    {
        DJI_Motor_t *motor = Wheel_Test_Get_Motor(wheel_test_id[index]);

        if (motor == NULL)
        {
            WHEEL_TEST_LOG("wheel %u: id %u not configured\r\n",
                           (unsigned int)index, (unsigned int)wheel_test_id[index]);
            continue;
        }

        WHEEL_TEST_LOG("wheel %u: id %u\r\n", (unsigned int)index, (unsigned int)wheel_test_id[index]);

        Wheel_Test_Hold(motor, 1000, WHEEL_TEST_TICKS, "forward");
        Wheel_Test_Hold(motor, -1000, WHEEL_TEST_TICKS, "reverse");
        Wheel_Test_Hold(motor, 0, 50U, "stop");
    }

    WHEEL_TEST_LOG("===== wheel test done =====\r\n");
}
