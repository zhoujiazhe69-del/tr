#include "vofa.h"

#include "usart.h"

#include <cstdio>
#include <cstring>

// usb_debug.h 没有 extern "C" 保护，C++ 里手动声明这两个接口
extern "C" bool USB_Debug_Write(const uint8_t *data, uint16_t length);
extern "C" void USB_Debug_Process(void);

namespace
{
constexpr uint8_t kMaxChannels = 8U;
constexpr uint8_t kFrameTail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};        // JustFloat 帧尾
}

class VofaStream
{
public:
    static void setMode(Vofa_Mode_e value);
    static void setTransport(Vofa_Transport_e value);
    static void send(const float *channels, uint8_t count);

private:
    static void write(const uint8_t *data, uint16_t length);
    static void sendJustFloat(const float *channels, uint8_t count);
    static void sendFireWater(const float *channels, uint8_t count);

    static Vofa_Mode_e mode;
    static Vofa_Transport_e transport;
};

Vofa_Mode_e VofaStream::mode = VOFA_MODE_JUSTFLOAT;
Vofa_Transport_e VofaStream::transport = VOFA_TRANSPORT_USB;

void VofaStream::setMode(Vofa_Mode_e value)
{
    mode = value;
}

void VofaStream::setTransport(Vofa_Transport_e value)
{
    transport = value;
}

// 出口分派：USB 走 1 KB 队列，UART1 直接阻塞发完
void VofaStream::write(const uint8_t *data, uint16_t length)
{
    if (transport == VOFA_TRANSPORT_UART1)
    {
        // 115200 下 36 字节约 3.1 ms，10 ms 超时足够
        (void)HAL_UART_Transmit(&huart1, data, length, 10U);
        return;
    }

    (void)USB_Debug_Write(data, length);
    USB_Debug_Process();
}

void VofaStream::send(const float *channels, uint8_t count)
{
    if ((channels == nullptr) || (count == 0U) || (count > kMaxChannels))
    {
        return;
    }

    if (mode == VOFA_MODE_FIREWATER)
    {
        sendFireWater(channels, count);
    }
    else
    {
        sendJustFloat(channels, count);
    }
}

void VofaStream::sendJustFloat(const float *channels, uint8_t count)
{
    uint8_t frame[kMaxChannels * sizeof(float) + sizeof(kFrameTail)];

    std::memcpy(frame, channels, count * sizeof(float));
    std::memcpy(&frame[count * sizeof(float)], kFrameTail, sizeof(kFrameTail));

    write(frame, static_cast<uint16_t>(count * sizeof(float) + sizeof(kFrameTail)));
}

void VofaStream::sendFireWater(const float *channels, uint8_t count)
{
    char line[160];
    int length = 0;

    for (uint8_t i = 0U; i < count; i++)
    {
        length += std::snprintf(&line[length],
                                sizeof(line) - static_cast<size_t>(length),
                                (i == 0U) ? "%.4f" : ",%.4f",
                                channels[i]);
    }

    line[length++] = '\n';

    write(reinterpret_cast<const uint8_t *>(line), static_cast<uint16_t>(length));
}

extern "C" void Vofa_Init(Vofa_Mode_e mode)
{
    VofaStream::setMode(mode);
}

extern "C" void Vofa_SetTransport(Vofa_Transport_e transport)
{
    VofaStream::setTransport(transport);
}

extern "C" void Vofa_Send(const float *channels, uint8_t count)
{
    VofaStream::send(channels, count);
}

extern "C" void Vofa_Send3(float ch0, float ch1, float ch2)
{
    const float channels[3] = {ch0, ch1, ch2};

    VofaStream::send(channels, 3U);
}
