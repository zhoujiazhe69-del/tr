#include "vofa_demo.h"

#include "main.h"
#include "vofa.h"

#include <cmath>

// 没接电机时先跑这个：VOFA+ 里应看到三条正弦，确认 USB 与协议没问题
extern "C" void Vofa_Demo_Run(void)
{
    float phase = 0.0f;

    // 无线调参走 USART1；用 USB 时改成 VOFA_TRANSPORT_USB
    Vofa_SetTransport(VOFA_TRANSPORT_UART1);

    for (;;)
    {
        Vofa_Send3(std::sin(phase), std::sin(phase * 2.0f), std::sin(phase * 0.5f));

        phase += 0.08f;
        HAL_Delay(10U);
    }
}
