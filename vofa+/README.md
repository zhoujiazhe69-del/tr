# VOFA+ 调参波形

给 TR 底盘调 PID 用的波形输出，C++ 实现，对外仍是 C 接口。可以走板载 USB CDC，也可以切到 USART1 接 PowerWriter 无线串口，调参时不用把电脑搬到车边。

## 文件

| 文件 | 作用 |
| --- | --- |
| `vofa.h` | 对外接口：`Vofa_Init`、`Vofa_SetTransport`、`Vofa_Send`、`Vofa_Send3` |
| `vofa.cpp` | JustFloat / FireWater 两种协议，USB 与 USART1 两个出口 |
| `vofa_demo.cpp/.h` | 三路正弦自检，用来先确认 VOFA+ 链路 |

## 两种出口

| 出口 | 切法 | 接线 |
| --- | --- | --- |
| USB CDC | `Vofa_SetTransport(VOFA_TRANSPORT_USB)` | 板载 USB 口接电脑，设备管理器里出现虚拟串口 |
| USART1 无线 | `Vofa_SetTransport(VOFA_TRANSPORT_UART1)` | PB14 → 无线接收端 RX，GND 共地 |

`Vofa_Demo_Run()` 和 `Wheel_Test_Run()` 里都已经选了 UART1；回桌面用 USB 时，把那一行改成 `VOFA_TRANSPORT_USB` 即可。

## 无线接线

| 板子 | 无线接收端 |
| --- | --- |
| PB14（USART1_TX） | RX |
| GND | GND |

只发不收，PB15 可以不接。接收端供电按 PowerWriter 说明书来。SWD 还是 PA13/PA14，烧录和串口走同一条无线链路，互不影响。

## PowerWriter 设置

1. 上位机连发射端，接收端接板子，选 WiFi 直连或局域网模式。
2. 串口参数设 115200、8 数据位、无校验、1 停止位，和板子一致。
3. 先用它自带的串口助手看一眼有没有数据；不确定链路时可以短接接收端 RX/TX 做自检。
4. 关掉串口助手释放端口，VOFA+ 再选同一个 COM。

代理串口带缓存和延迟，数据量大了会溢出。当前 100 Hz × 3 通道（16 字节一帧，1.6 KB/s）没有压力；以后要 1 kHz，把 USART1 和无线串口一起提到 460800 或 921600。

## VOFA+ 设置

- 数据源选“串口”，端口选发射端对应的 COM。
- 数据格式选 **JustFloat**（默认），通道数 3。
- 波形图 X 轴用时间即可。

三个通道的顺序：

| 通道 | 含义 |
| --- | --- |
| 0 | 目标转速（rpm） |
| 1 | 实际转速（rpm） |
| 2 | 反馈电流 |

想用文本协议就把初始化改成 `Vofa_Init(VOFA_MODE_FIREWATER)`，VOFA+ 里数据格式选 FireWater；文本每行 `ch0,ch1,ch2`，方便直接看数，但速率低一些。

## 接入

1. `User/CMakeLists.txt` 已把 `../vofa+/vofa.cpp`、`../vofa+/vofa_demo.cpp` 加进构建，头文件路径也加了，不用再改。
2. 调参的地方 `#include "vofa.h"`，然后按通道发：

```c
Vofa_SetTransport(VOFA_TRANSPORT_UART1);
Vofa_Send3((float)motor->target_speed, (float)motor->speed, (float)motor->current);
```

`Vofa_Send3` 每调一次发一帧。UART1 是阻塞发送，115200 下 3 通道一帧约 1.4 ms，放在 10 ms 周期里没问题；1 kHz 热路径里发就要换 DMA 或提波特率。

## 先自检

没接电机、或者电机 ID 还没填时，把 `Core/Src/main.c` 里这一行取消注释再烧录：

```c
// Vofa_Demo_Run();
```

VOFA+ 里应看到三条正弦（频率 1:2:0.5）。看不到就依次查：PB14 有没有接到接收端 RX、两边波特率是否都是 115200、COM 有没有被 PowerWriter 串口助手占着、协议是否选成 JustFloat。

## 和 printf 共用

- `printf` 走 USB CDC；切到 UART1 后 printf 不会混进波形，但 UART1 上也不要再打印别的文本。
- `test/chassis/wheel_test.c` 里 `WHEEL_TEST_VOFA` 为 1 时已经把 printf 静音了。
- 单用 printf 时记得周期性调 `USB_Debug_Process()`，当前工程没有别的地方调它。
