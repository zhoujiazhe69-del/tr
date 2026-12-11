# VOFA+ 调参波形

给 TR 底盘调 PID 用的串口波形输出，走板载 USB CDC（虚拟串口），C++ 实现，对外仍是 C 接口。

## 文件

| 文件 | 作用 |
| --- | --- |
| `vofa.h` | 对外接口：`Vofa_Init`、`Vofa_Send`、`Vofa_Send3` |
| `vofa.cpp` | JustFloat / FireWater 两种协议和 USB 发送 |
| `vofa_demo.cpp/.h` | 三路正弦自检，用来先确认 VOFA+ 链路 |

## 接入

1. `User/CMakeLists.txt` 已把 `../vofa+/vofa.cpp`、`../vofa+/vofa_demo.cpp` 加进构建，头文件路径也加了，不用再改。
2. 调参的地方 `#include "vofa.h"`，然后按通道发：

```c
Vofa_Send3((float)motor->target_speed, (float)motor->speed, (float)motor->current);
```

`Vofa_Send3` 每调一次就往 USB 队列塞一帧，并顺手调 `USB_Debug_Process()` 把队列推出去；放在 1 kHz 任务里也没问题。

## VOFA+ 设置

- 数据源选“串口”，端口选 `STMicroelectronics Virtual COM Port`（设备管理器里的那个 COM 号）。
- USB CDC 是虚拟串口，波特率随便填，一般 115200。
- 数据格式选 **JustFloat**（默认），通道数 3。
- 波形图 X 轴用时间即可。

三个通道的顺序：

| 通道 | 含义 |
| --- | --- |
| 0 | 目标转速（rpm） |
| 1 | 实际转速（rpm） |
| 2 | 反馈电流 |

想用文本协议就把初始化改成 `Vofa_Init(VOFA_MODE_FIREWATER)`，VOFA+ 里数据格式选 FireWater；文本每行 `ch0,ch1,ch2`，方便直接看数，但速率低一些。

## 先自检

没接电机、或者电机 ID 还没填时，把 `Core/Src/main.c` 里这一行取消注释再烧录：

```c
// Vofa_Demo_Run();
```

VOFA+ 里应看到三条正弦（频率 1:2:0.5）。看不到就查 USB 枚举、COM 号、协议是否选成 JustFloat。

## 和 printf 共用 USB 的注意点

- `printf` 也走同一个 USB CDC 队列，混在一起会把 JustFloat 的二进制流冲乱。调参时不要同时 printf；`test/chassis/wheel_test.c` 里的 `WHEEL_TEST_VOFA` 为 1 时已经把这些 printf 静音了。
- 当前工程里 `USB_Debug_Process()` 原本没有地方调用，所以单靠 `printf` 其实发不出去；本模块每帧发送后会调它。以后要在别处单独用 printf，也得周期性调一次。
