# STM32 控制工程

公共业务、接口、测试和工具共用；每块板子的初始化、硬件实现与配置集中存放。
当前统一构建已接入 STM32H723VGT6 和 STM32F407ZGT6。

```text
Code/
├── boards/h723/
│   ├── Code.ioc                   CubeMX 配置
│   ├── Core/ Drivers/             原有初始化、HAL 和 CMSIS
│   ├── USB_DEVICE/ Middlewares/   原有 USB CDC 初始化及协议栈
│   ├── bsp/                       H723 的 CAN、UART、SPI、USB、时间和 SysTick 实现
│   ├── Config/                    H723 的 FreeRTOSConfig.h 和 board_config.c
│   ├── cmake/                     原有 CubeMX 构建文件、板级编译参数
│   ├── board.cmake                向顶层构建提供 H723 的源码和设置
│   ├── openocd.cfg                这块板子的下载配置
│   ├── startup_stm32h723xx.s
│   └── STM32H723XG_FLASH.ld        保留原有自定义内存布局
├── boards/f407/                   F407 的 CubeMX 工程、板级实现与下载配置
├── BSP/                           公共接口、板级配置类型、CAN 检查和回调分发
├── User/                          共用算法、设备协议和控制业务
├── FreeRTOS/                      共用内核与移植层源码
├── tests/                         通过公共接口执行的测试，fakes/h723/ 存放 HAL 模拟
├── tools/                         接受板子参数的共用脚本
├── cmake/                         选择板级工具链
├── CMakeLists.txt                 统一构建入口
└── CMakePresets.json              板子与编译模式选择
```

## 编译

需要 `cmake`、`ninja`、`arm-none-eabi-gcc` 在 PATH 中。从仓库根目录执行：

```bash
cmake --preset h723-debug
cmake --build --preset h723-debug
```

产物为 `build/h723-debug/Code.elf`。Release 使用 `h723-release`，产物为
`build/h723-release/Code.elf`。原来的 `Debug`、`Release` 名称保留为根目录预设的别名。
F407 使用 `f407-debug` 或 `f407-release`，产物分别位于 `build/f407-debug/`
和 `build/f407-release/`。

VS Code 中先通过 `CMake: Select Configure Preset` 选择板子和构建模式，例如
`f407-debug` 或 `h723-debug`。`Ctrl+Shift+B` 会配置并构建当前选中的预设；
`DAPLink: Flash` 会先配置、构建，再烧录该预设的固件，编译失败则停止。
任务依赖已安装的 CMake Tools 扩展，不需要手动修改 `tasks.json` 中的板名或路径。

统一从仓库根目录构建，板内的 `board.cmake` 只提供板级源码和设置。
此前 `build/Debug`、`build/Release`、`build/h723-board-*` 中的产物不再用于新构建。

## 接口与配置

- `BSP/bsp_can.h` 保留原有 Start / Send / RegisterRxCallback 接口。
  `BSP/bsp_can.c` 负责公共检查、回调管理；`boards/h723/bsp/bsp_can_port.c` 负责 HAL 收发。
- 遥控层只使用 `BSP_UART_StartReceive(BSP_UART_REMOTE, callback)`。
  H723 后端绑定 UART7，保留 64 字节循环 DMA 和接收中断。回调仍在中断上下文执行，
  `NULL/0` 表示接收错误，解析层重置组帧并等待下次 `RC_Receive()` 重启。
- BMI088 通过公共 SPI 和时间接口访问硬件；USB 调试通过公共 USB 接口发送。
- `BSP/board_config.h` 声明公共配置类型；`boards/h723/Config/board_config.c` 提供 H723 的配置值。
  当前为三路 CAN、UART7 遥控、BMI088 和 USB。未提供的 CAN/串口用途返回明确的不支持状态。
- `boards/h723/Config/FreeRTOSConfig.h` 保留该板的内核配置。
  SysTick 实现在 `boards/h723/bsp/bsp_tick_port.c`，原有中断方式和调度器启动代码保留。
  CAN 回调沿用初始化阶段注册的方式，不应在接收中断启用后并发修改注册表。

## 上板模块调试

程序入口沿用所选板子的 `main()`：

- H723：`boards/h723/Core/Src/main.c`。
- F407：`boards/f407/Core/Src/main.c`。

两块板的 `main()` 都在外设初始化后调用 `test_init()`，并在主循环按 `TEST_RUN_PERIOD_MS` 每 2 ms 调用 `test_run()`。
`test_init()` 初始化时间基准、注册 DJI/DM 反馈并启动当前板子的 CAN。在 `User/test/test.c` 每次启用一组初始化和周期调用，给定值可在调试器中修改。

| 上板测试 | 初始化 | 周期调用 | 调试器给定值 |
| --- | --- | --- | --- |
| 两级抬升 | `test_lift_init_status = lift_init();` | `test_lift()` | `test_lift1_angle_rad`、`test_lift2_angle_rad`，相对零位的输出轴角度，初始 `NaN`，设为有限角度后才发送该级目标 |
| 大地夹爪 | `test_ground_init_status = ground_init();` | `test_ground_grip()` | `test_ground_speed_rad_s`，正数夹取、负数松开、零停止 |
| 天空夹爪 | `sky_init()` | `test_sky_grip()` | `test_sky_speed_rad_s`，正数夹取、负数松开、零停止 |
| 底盘遥控 | `remote_init()` | `remote_run()` | 遥控通道值 |
| 天空三电机（当前入口） | `remote_sky_only_init()` | `remote_run()` | CH5、CH8、CH9 |

DM 反馈可在 `dm_motor` 中查看，M2006 和 M3508 反馈分别在 `motor_2006`、`motor_3508` 的对应 ID 对象中查看。每个固件只使用所选板子的一个 `main()`，按普通预设编译和烧录。

实物配置前，天空夹爪和两级抬升的电机 ID 为 0，跳过对应电机的输出。大地夹爪沿用 CAN1 上的 `0x03`。
电调 ID、机械零位和行程以实物为准，参数位置见 [机械臂参数清单](Dos/机械臂参数清单.md)。

### 遥控四麦轮

代码在 `User/test/remote.c/.h`，沿用正式的遥控接收、`Wheel_Control()` 和 DJI 速度环发送接口：

| 遥控通道 | 底盘功能 | 解算输入 |
| --- | --- | --- |
| CH1，`Elrs.ch[0]` | 暂不使用 | 不参与计算 |
| CH2，`Elrs.ch[1]` | 只前进，CH3 回中时使用 | `vy` |
| CH3，`Elrs.ch[2]` | 前进、后退，优先于 CH2 | `vy` |
| CH4，`Elrs.ch[3]` | 左右平移 | `vx` |

底盘通道已经在接收层去中值、加死区，测试层不重复处理。
`REMOTE_FORWARD_SCALE`、`REMOTE_FORWARD_ONLY_SCALE`、`REMOTE_SIDE_SCALE` 默认均为 1，
单位为 rpm/通道值，可按实际方向和速度调整正负号与倍率。CH2 只采用换算后的正值，自转分量 `vw` 固定为 0。
四轮方向、200 rpm 的轮速死区和现有限幅沿用 `Wheel_Control()`。

底盘暂按四个 M3508 接入，CAN 和电机 ID 待定，参数在 `remote.h`：
`REMOTE_CAN` 暂用 CAN1，`REMOTE_LF_ID/RF_ID/RB_ID/LB_ID` 分别对应左前、右前、右后、左后。
四个 ID 默认 0，不向对应电机发送指令；按实物型号和接线确认后填写 1~8，与同路其他电机避免 ID 冲突。
仅对已配置电机初始化速度环，参数沿用已有 M3508 初值；未收到反馈时只发送零输出以建立反馈映射。
调试器可观察 `remote_chassis` 的三个输入分量和四轮目标转速，配置 ID 前也能查看解算结果。
遥控接收沿用当前实现，尚未增加 CRC 校验和断联超时处理。

当前入口仅控制 CAN2 上的天空 M2006 夹爪、调高达妙和翻转 M3508。上电后等待遥控开关动作，首帧只记录开关位置。CH5（A）第一次上升沿转到 `1.618 rad`，下一次上升沿回到 `3.1741 rad`，之后交替。CH8（B）在夹取与张开确认零点之间交替。CH9 拨入第 3 档触发 M3508 翻转。

联调入口 `remote_init()` 由 `remote.h` 中的 `REMOTE_MODE` 选择机械臂模式。大地和球模式共用大地达妙夹爪与大地吸盘，使用 CH8 切换夹取与松开。联调时 CH10 为正则吸取，为零或负值则停止吸取。

## 两级抬升

调试代码放在 `User/test/lift.c`，接口在同目录的 `lift.h`，先初始化，再周期控制：

- `lift_init()`：CAN 启动后调用一次，初始化 M3508 PID，并配置、使能 DM4340。
  返回 `BSP_CAN_OK` 后开始控制；初始化中的配置等待共 15 ms。
- `first_lift(angle)`：一级 DM4340，MIT 位置控制。
- `second_lift(angle)`：二级 M3508，位置、速度串级控制。

`angle` 为相对各自机构零位的输出轴目标角度，单位 rad，增大对应上升，
0 为回到机构零位。控制函数在同一任务或裸机循环中每 1~5 ms 调用。
先调用 `DM_Motor_Init()`、`DJI_Motor_Init()` 注册回调，再启动 CAN，最后调用 `lift_init()`。

参数在 `User/test/lift.h`：`LIFT1_*` 为一级，`LIFT2_*` 为二级。参数名、当前值和中文注释见 [机械臂参数清单](Dos/机械臂参数清单.md)。
两级共用 `LIFT_CAN`，跟随 M2006 的 `SKY_CAN`。CAN 分配待定，当前宏保留 CAN2 作为占位值；两个 ID 暂为 0，配置后使用。
一级选对应的 DM4340 ID；二级电调 ID 为 1~8，与同路 M2006 使用不同 ID。
`LIFT1_ZERO` 使用 DM 反馈的 rad，`LIFT2_ZERO` 使用转子累计编码值。
M3508 累计编码值从首次反馈处开始计数，首次收到反馈后进入位置控制。

M3508 减速比使用 `3591/187`，见 [DJI 官方使用说明，第 13 页](https://rm-static.djicdn.com/robomasters/public/document/RoboMaster%20M3508%20P19%20Brushless%20DC%20Gear%20Motor%20V1.0.pdf#page=13)。
PID 初值沿用现有代码，在 `lift_init()` 中调整；目标按实际机构行程给定。

## 夹爪使用

调试代码在 `User/test/Arm_control.c`，接口在同目录的 `Arm_control.h`，与抬升采用相同的初始化、周期控制写法：

- `sky_init()` 初始化天空夹爪和翻转机构。`sky_grip_init()` 准备新一轮天空夹爪零点确认。
- `ground_init()`：配置并使能 DM4340，返回 `BSP_CAN_OK` 后开始控制；配置等待共 15 ms。
- `sky_grip(speed)` 的正值为夹取速度幅值，单位为输出轴 rad/s。负值张开确认零点，0 输出零电流。
- `sky_grip_confirm_zero()` 周期控制夹爪张开，张开方向的电流连续过阈值时记录机械零点并停止。`sky_release()` 可用于调试时启动张开并确认零点。
- `ground_grip(speed)`：大地夹爪正数为夹取速度，负数触发松开，0 失能停止并清除 A 目标锁定。
- `ground_release()`：清除 A 目标锁定，用 MIT 位置控制回到起始夹取的机械零点。松开期间周期调用，可在零点保持。

外部先调用 `DM_Motor_Init()`、`DJI_Motor_Init()` 注册所需回调，再启动使用的 CAN，
最后调用对应夹爪初始化。控制函数由同一任务或裸机循环每 1~5 ms 调用。
停止后再次给大地夹爪非零速度，会重新使能；配置流程只在 `ground_init()` 执行。

天空 M2006 的 C610 使用 CAN2、ID 2。大地夹爪暂用 CAN1，`GROUND_ID` 为 `0x03`。

首次用 CH8 请求夹取后，夹爪先以输出轴 `+10 rpm` 向张开端运动以确认零点。C610 张开方向的转矩电流连续超过 3.5 A 达 100 ms 时，记录确认帧的累计编码值为机械零点并输出零电流。零点确认后，夹取以 `−10 rpm` 运行，行程相对该零点计算。

夹取行程在 `(-1862744, 0]` 内且转矩电流绝对值超过 3.5 A 达 300 ms 时，位置环锁定确认帧的位置。累计编码差降到 `−1862744` 时锁定零电流，下一次 CH8 上升沿重新执行张开零点确认。

大地夹取顺序保持不变：先按速度靠近，进入检测区间后切换位置控制到 B，
区间内反馈扭矩绝对值超过阈值后锁定 A，直到松开或停止。
参数在 `User/test/Arm_control.h`：`GROUND_ZERO` 为起始夹取位置对应的 DM 反馈角度，默认 0 rad。`GROUND_MIN/MAX` 为检测区间，`GROUND_A/B` 为两个夹取目标，
`GROUND_KP/KD` 为 MIT 增益，`GROUND_TORQUE` 为扭矩阈值。
位置单位为 DM 反馈的输出轴 rad，扭矩单位为 N·m；位置 0 是实际位置，阈值 0 表示关闭判断。
`GROUND_GRIP_HOLDING` 表示已锁定 A 目标，实际动作效果仍需上板观察。

夹爪、抬升文件已按原文件名集中到 `User/test/`，参数分别保留在模块头文件和初始化函数中，源码继续通过 `User/CMakeLists.txt` 编入固件。
`test.h` 汇总调试接口；板级入口和任务中尚未加入夹爪调用。

控制模块的具体写法总结在 [Dos/控制模块代码风格.md](Dos/控制模块代码风格.md)。

查参数名、具体数值、中文说明和原代码位置看 [Dos/机械臂参数清单.md](Dos/机械臂参数清单.md)。

## CubeMX 与自定义硬件配置

打开 `boards/h723/Code.ioc`。时钟、引脚、CAN 位时序、DMA、NVIC 和链接脚本保留原值，
实际配置以这块板子的原理图和已有工程为准。

生成前确认最终输出目录为 `boards/h723/`。根目录的公共代码和脚本继续使用同一套接口。
CubeMX 生成的板内构建入口不作为日常构建入口；统一从仓库根目录构建。
重新生成后检查板级工具链仍指向现有的 `STM32H723XG_FLASH.ld`，避免覆盖自定义布局。

## 公共测试与工具

主机测试通过公共 BSP 接口检查行为；H723 的 HAL 模拟实现集中在根目录 `tests/fakes/h723/` 中。

```bash
python3 tools/run_host_tests.py --board h723
```

检查 CAN 能力限制、参数检查、错误传播和回调分发，以及 UART DMA 接收、回绕与错误恢复。
主机检查和交叉编译不能代替上板验证。

下载工具共用一个脚本，按板子选择下载配置和根目录构建产物。先编译，再预览或执行：

```bash
python3 tools/flash.py --board h723 --config Debug --dry-run
python3 tools/flash.py --board h723 --config Debug
```

第二条命令会实际访问硬件，需要 PATH 中有 `openocd`，并连接好 CMSIS-DAP/SWD。
VS Code 的 `DAPLink: Flash` 任务先构建，再把当前构建目录传给该公共脚本。
脚本读取 `CMakeCache.txt` 中的 `BOARD`、`CMAKE_BUILD_TYPE` 和工程路径，
自动选择 `boards/<board>/openocd.cfg` 与该目录中的 `Code.elf`；
缺失固件、无效缓存或其他工程的构建目录会报错并停止。
这里跟随的是 CMake 中选择的板子，连接的实物板仍需与该选择一致。

也可以在终端按构建目录预览下载命令，预览不会访问下载器：

```bash
python3 tools/flash.py --build-dir build/f407-debug --dry-run
python3 tools/flash.py --build-dir build/h723-debug --dry-run
```

下载脚本的电脑端检查：

```bash
python3 -m unittest discover -s tests -p test_flash.py
```
