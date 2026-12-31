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
│   ├── FreeRTOS/                  H723 的手动移植内核和 Cortex-M7 移植层
│   ├── cmake/                     原有 CubeMX 构建文件、板级编译参数
│   ├── board.cmake                向顶层构建提供 H723 的源码和设置
│   ├── openocd.cfg                这块板子的下载配置
│   ├── startup_stm32h723xx.s
│   └── STM32H723XG_FLASH.ld        保留原有自定义内存布局
├── boards/f407/                   F407 的 CubeMX 工程、板级实现与下载配置
│   ├── Config/                    F407 的 FreeRTOSConfig.h 和 board_config.c
│   └── FreeRTOS/                  F407 的手动移植内核和 Cortex-M4F 移植层
├── BSP/                           公共接口、板级配置类型、CAN 检查和回调分发
├── User/                          共用算法、设备协议和控制业务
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
F407 的常规固件上电循环执行大地夹箱、抬升和搬下。达妙接 CAN1，M3508 接 CAN2。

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
  H723 后端绑定 UART7，64 字节循环 DMA 接收缓冲区由链接脚本放在 RAM_D1 的 `.uart7_rx` 段，供 DMA1 访问。回调仍在中断上下文执行，
  `NULL/0` 表示接收错误，解析层重置组帧并等待下次 `RC_Receive()` 重启。
- BMI088 通过公共 SPI 和时间接口访问硬件；USB 调试通过公共 USB 接口发送。
- `BSP/board_config.h` 声明公共配置类型；`boards/h723/Config/board_config.c` 提供 H723 的配置值。
  当前为三路 CAN、UART7 遥控、BMI088 和 USB。未提供的 CAN/串口用途返回明确的不支持状态。
- F407 和 H723 各自在 `boards/<board>/FreeRTOS/` 存放手动移植的 FreeRTOS Kernel V10.5.1。
  顶层 CMake 编译所选板的内核源码，F407 使用 Cortex-M4F 移植层，H723 使用 Cortex-M7 r0p1 移植层。
  各板使用自己的 `Config/FreeRTOSConfig.h`，堆大小分别为 40 KiB 和 75 KiB。
  F407 的 HAL 与 FreeRTOS 共用 SysTick。H723 的 HAL 使用 TIM6，FreeRTOS 使用 SysTick。
- CAN 回调在初始化阶段注册，应在启用接收中断前完成。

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
| 上层遥控测试（不控制底盘） | `remote_arm_init()` | `remote_run()` | CH6 切换大地、球、天空 |
| 底盘和机械臂遥控（常规入口） | `remote_init()` | `remote_run()` | CH6 选择大地、球或天空模式 |
| 天空三电机和吸盘（独立调试） | `remote_sky_only_init()` | `remote_run()` | CH5、CH7、CH8、CH9 |

DM 反馈可在 `dm_motor` 中查看，M2006 和 M3508 反馈分别在 `motor_2006`、`motor_3508` 的对应 ID 对象中查看。每个固件只使用所选板子的一个 `main()`，按普通预设编译和烧录。

电机总线统一在 `User/test/motor_can.h` 设置。常规遥控、单模块测试和 HC04 调参按同一接线收发。

| 总线 | 电机 | 常规固件 ID |
| --- | --- | --- |
| CAN2（DJI） | 天空夹爪 M2006 | 6 |
| CAN2（DJI） | 天空翻转 M3508 | 5 |
| CAN2（DJI） | 二级抬升 M3508 | 7 |
| CAN2（DJI） | 四个底盘 M3508 | 待分配 |
| CAN1（达妙） | 大地与球共用的夹爪 DM4340P | 1 |
| CAN1（达妙） | 天空 DM4310 | 2 |
| CAN1（达妙） | 一级抬升 DM4340P | 3 |

同一路的电机 ID 不能重复。常规固件中，待分配的 ID 为 0，对应电机跳过输出。
电调 ID、机械零位和行程以实物为准，参数位置见 [机械臂参数清单](Dos/机械臂参数清单.md)。

### F407 上层遥控测试

接收机 TX 接 USART2 的 PA3（RX），接收机与主板共地，使用 CRSF、420000 波特率、8N1。DJI 接 CAN2，达妙接 CAN1。

```bash
cmake --preset f407-arm-remote
cmake --build --preset f407-arm-remote
```

串口烧录文件为 `build/f407-arm-remote/f407-arm-remote.hex`。用 DAPLink 时在 VS Code 选择 `f407-arm-remote` 预设。这个预设关闭 HC04 调参，跳过底盘初始化和轮速控制，每 2 ms 运行上层遥控。天空旋转（CAN1 ID 2）、大地夹爪（ID 1）和一级抬升（ID 3）在遥控首帧前配置 MIT 并使能。等待遥控时周期发送零增益、零前馈的待机指令，初始化发送失败会续发。反馈未到时查询电机的反馈 CAN ID（MST_ID）。H723 的对应预设为 `h723-arm-remote`，串口和固件与 F407 不通用。

首次空载测试先支撑好机构，准备独立断电。将 CH6 放中档，CH5、CH7、CH8、CH9 拨到负档，CH10 回中。先在调试器里确认 `Elrs.E` 为 2。各档动作见[机械臂模式切换](#机械臂模式切换)。

- 大地模式等 CH8 重新拨入高档执行展开或收回。球模式的共用夹爪等 CH9 的新拨动，二级 M3508 由 CH10 控制，首次运行先向最高位寻零。要停在最高位，可先将 CH10 置于 −100。切到大地或天空时，已寻零的二级保持切档位置，未完成的寻零暂停。
- 天空模式下 CH5 发出 DM 下放指令时开气泵，CH8 上升沿关气泵。第一次用 CH9 夹取时，M2006 先向张开方向寻零。
- 球夹爪的角度未标定时只执行一级抬升。遥控停帧没有超时停机保护，不能用关闭发射机代替急停。

### F407 大地上电夹箱

上电前将夹爪张开。一级先到 2.4 rad，一级到位后达妙夹爪开始夹取。确认夹住后，一级升到 8 rad，到位后调用 `ground_putdown_start()`。下降期间保持夹紧，一级到达 2.4 rad 后才松爪。夹空时一级保持 2.4 rad 并松爪。确认夹爪张开后开始下一轮，M3508 保持零电流。

```bash
cmake --preset f407-debug
cmake --build --preset f407-debug
python3 tools/flash.py --build-dir build/f407-debug
```

该固件的夹爪和一级抬升 ID 分别为 1 和 3，M3508 为 ID 7。`f407-arm-box-auto` 使用 CAN2 接达妙、CAN1 接 M3508。`f407-arm-box-auto-dm-can1` 使用 CAN1 接达妙、CAN2 接 M3508。烧录脚本校验后会复位并启动流程。

### F407 HC04 调参

HC04 接 USART3，默认 9600 8N1。选择 `f407-hc04-tuning` 预设，产物位于 `build/f407-hc04-tuning/`。切回常规入口时选择 `f407-debug`。
HC04 的 DM 接 CAN1，天空 DM4310 为 ID 2，大地 DM4340P 为 ID 1，可分别单独连接测试，均用 MIT 模式。抬升 M3508 接 CAN2，默认与遥控共用 `LIFT2_ID`（ID 7）。大地张开目标为 1.35 rad，夹取目标为 −1.2 rad，开合轨迹速度为 3 rad/s。

| HC04 按键 | 动作 |
| --- | --- |
| 1 | 选择天空 DM 的滑块和曲线 |
| 2 | 查看大地 DM 曲线，参数固定 |
| 5 | 天空 DM 使能，再按失能 |
| 6 | 大地 DM 使能，再按失能 |
| 7 | 大地方块在夹取和张开之间切换 |
| 8 | 天空方块在直立和水平之间切换 |
| 9 | 请求 M3508 抬升第 3 档，首次请求先寻零 |

按键使用非自锁模式，发送 `[k,键号,d]` 和 `[k,键号,u]`。滑块发送 `[s,滑块号,数值]`，数值用 0～100。选中天空 DM 后，滑块 1 调 Kp（0～40），滑块 2 调 Kd（0.05～5），滑块 3 调旋转速度（1～5 rad/s）。天空遥控和 HC04 共用默认值 Kp 14.2、Kd 0.5、速度 3 rad/s，对应滑块 35.5、10、50。滑块修改值只保存在 RAM。天空使用空载重力前馈 `0.26 + 1.23 × cos(反馈角度)` N·m。

大地在 HC04 和遥控中均使用固定参数 Kp 100、Kd 5、速度 3 rad/s，前馈扭矩为 0，估算指令扭矩上限为 5 N·m。参数行显示所选电机的 `P`、`D` 和速度 `V`。

旧版小程序使用 `kp`、`ki`、`kd` 标识三个滑块。固件按滑块顺序处理，`ki` 对应天空 Kd，`kd` 对应天空旋转速度。新版也可以用 `speed` 或数字 `3` 发送旋转速度百分比。

小程序曲线帧为 `[p,位置给定,实际位置,反馈扭矩]`。前两路单位为 rad，第三路为所选 DM 的带符号反馈扭矩，单位为 N·m。启用 `HC04_TX_JUSTFLOAT=1` 时，六路依次为反馈力矩、保留通道（0）、实际速度、实际位置、位置误差和位置给定。

两台 DM 开机等待按键。按 5 或 6 时，HC04 向对应电机发送 MIT 切换和使能指令，取得位置反馈后保持当前角度。按 8 或 7 切换动作目标，HC04 从反馈角度推进位置给定。若此时电机仍报告失能，HC04 会向该电机再发送一次使能指令。界面根据电机回报显示 `ON` 或 `OFF`，`CAN RX OK` 表示已收到所选电机的反馈。使能后还未收到反馈时，HC04 会查询一次电机的反馈 ID。串口接收异常时清空错误报文并恢复接收。

### DJI 电机发送周期

两块板的 `test_run()` 共用 `User/test/test.h` 中的 `TEST_RUN_PERIOD_MS`，默认 2 ms。
在 `DJI_Motor_BeginCycle()` 和 `DJI_Motor_EndCycle()` 之间，沿用 `CANx_Send_DJI_Motor()` 计算并缓存各电机输出。
周期末按 CAN 总线和控制 ID（`0x200`、`0x1FF`、`0x2FF`）分别发送，每个有更新的组只发一帧。
同组未更新的槽位置零，需要持续输出的电机应每周期更新。整组无更新时不发帧。
初始化等周期外调用仍立即发送。可在调试器观察 `dji_tx_failed_cycles`，发送失败的旧帧不会留到下一周期。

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

底盘暂按四个 M3508 接入，电机 ID 待定，参数在 `remote.h`。
`REMOTE_CAN` 使用 CAN2，`REMOTE_LF_ID/RF_ID/RB_ID/LB_ID` 分别对应左前、右前、右后、左后。
四个 ID 默认 0，不向对应电机发送指令；按实物型号和接线确认后填写 1~8，与同路其他电机避免 ID 冲突。
仅对已配置电机初始化速度环，参数沿用已有 M3508 初值；未收到反馈时只发送零输出以建立反馈映射。
调试器可观察 `remote_chassis` 的三个输入分量和四轮目标转速，配置 ID 前也能查看解算结果。
遥控接收沿用当前实现，尚未增加 CRC 校验和断联超时处理。

### 机械臂模式切换

常规入口 `remote_init()` 在启动时初始化各机构，`remote_run()` 收到首帧后按 CH6（E）实时选择模式。首帧和串口接收恢复时记录 CH5、CH7、CH8、CH9 的开关位置。CH7 切入天空时只记录当前档位，后续拨动才累计。

| CH6 | 模式 | CH7（F） | CH9（C）拨入第 3 档 | CH10（S2） |
| --- | --- | --- | --- | --- |
| −100 | 大地 | 不使用 | 不使用 | 不使用 |
| 0 | 球 | 一级达妙抬升，低档受夹爪互锁 | 球夹爪按球模式角度开合 | 二级 M3508 高度 |
| +100 | 天空 | 翻转 M3508，高档 +90°，低档 −90°，中档保持 | M2006 切换夹取和张开寻零 | 不使用 |

CH6 切换输入归属。天空机构已启动的夹取、翻转、达妙目标和吸盘状态在其他模式中继续保持。两级抬升由大地和球共用。大地用 CH8 触发展开和收回，一级跟随流程，二级保持。切入天空时，一级锁存切档位置并维持闭环和前馈，已寻零的二级也锁存切档位置。共用夹爪在切档时清除旧目标并维持使能。进入球模式后，重新将 CH9 拨入第 3 档才开始夹取。空闲的达妙继续发送待机帧。大地吸盘遥控停用。

球模式用 CH7 控制一级抬升，CH10 控制二级抬升。CH9 首次拨入第 3 档时以 6 rad/s 的轨迹速度夹取到 −7.5 rad，下一次拨入时以 3 rad/s 张开到 1.35 rad。球模式的角度和夹取速度在 `User/test/Arm_control.h` 配置。

天空模式控制天空吸盘、CAN2 上的 M2006 夹爪和翻转 M3508，以及 CAN1 上的 DM4310。CH5（A）第一次上升沿转到直立位 `1.5708 rad`，下一次上升沿下放到水平位 `0 rad`，之后交替。切入天空的交接期间收到 CH5 上升沿时，交接完成后再执行。CH9（C）每次拨入第 3 档时，M2006 在夹取与张开确认零点之间切换，保持档位不会重复触发。CH7（F）每次进入高档给 M3508 输出轴目标加 90°，进入低档减 90°，回中档和保持原档都维持目标。累计只在天空模式下进行，输出轴速度上限为 30 rpm。翻转电机的 `SKY_ARM_M3508_ID` 为 5。

H723 和 F407 的两路吸盘均为高电平吸合、低电平关闭。F407 的天空吸盘接 PF2（`SUCTION_EN`），球吸盘接 PF3（`BALL_SUCTION_EN`）。H723 的天空吸盘接 PC8，球吸盘接 PC7。天空模式下 CH5 请求 DM 下放时开启，CH8（B）上升沿关闭。同一帧收到两个请求时以关闭为准。球模式由 CH8（B）控制，高档开启，低档关闭。两路上电均为低电平，退出各自模式或遥控停帧后保持最近的输出电平。

`remote_sky_only_init()` 仅用于独立调试天空机构，忽略 CH6 且不控制底盘。

## 两级抬升

调试代码放在 `User/test/lift.c`，接口在同目录的 `lift.h`，先初始化，再周期控制：

- `lift_init()`：CAN 启动后调用一次，初始化 M3508 PID，并配置、使能 DM4340P。
  返回 `BSP_CAN_OK` 后开始控制；初始化中的配置等待共 15 ms。
- `first_lift(angle)`：一级 DM4340P，MIT 位置控制。
- `second_lift(angle)`：二级 M3508，位置、速度串级控制。

`angle` 为相对各自机构零位的输出轴目标角度，单位 rad，增大对应上升，
0 为回到机构零位。控制函数在同一任务或裸机循环中每 1~5 ms 调用。
先调用 `DJI_Motor_InitBus(MOTOR_DJI_CAN)` 和 `DM_Motor_InitBus(MOTOR_DM_CAN)` 注册回调，启动两路 CAN 后调用 `lift_init()`。

参数在 `User/test/lift.h`：`LIFT1_*` 为一级，`LIFT2_*` 为二级。参数名、当前值和中文注释见 [机械臂参数清单](Dos/机械臂参数清单.md)。
一级 DM4340P 使用 `LIFT1_CAN`（CAN1），二级 M3508 使用 `LIFT_CAN`（CAN2）。`LIFT1_ID` 为 3，`LIFT2_ID` 为 7。

球模式收到一级使能反馈后，CH7 独立选择一级目标，CH10 按原始分辨率线性给定二级位置。调试时可查看 `lift1_can_status` 的发送结果和 `dm_motor.DM4340p2_ID3` 的 `received`、`ERR` 与 `rx_ms`。

| 通道 | −100 | 0 | +100 |
| --- | --- | --- | --- |
| CH7（F）球模式一级目标 | 发出张开指令后 0 rad，其余情况 3.5 rad | 3.5 rad | 8 rad |
| CH10（S2）二级相对编码计数 | 0（最高） | 158234（半行程） | 316467（最低） |

球模式下，CH7 低档只在发出张开指令后给定 0 rad。夹爪处于夹取或空闲状态时，球模式低档给定 3.5 rad。

`LIFT1_ZERO` 使用 DM 反馈的 rad，`LIFT2_ZERO` 使用转子累计编码值。
M3508 累计编码值从首次反馈处开始计数。遥控抬升通过 `second_lift_run()` 先寻零，确认最高位后再按 CH10 给定相对位置。

M3508 减速比使用 `3591/187`，见 [DJI 官方使用说明，第 13 页](https://rm-static.djicdn.com/robomasters/public/document/RoboMaster%20M3508%20P19%20Brushless%20DC%20Gear%20Motor%20V1.0.pdf#page=13)。
PID 初值沿用现有代码，在 `lift_init()` 中调整；目标按实际机构行程给定。

## 夹爪使用

调试代码在 `User/test/Arm_control.c`，接口在同目录的 `Arm_control.h`，与抬升采用相同的初始化、周期控制写法：

- `sky_init()` 初始化天空夹爪、DM4310 和翻转机构。`sky_grip_init()` 准备新一轮天空夹爪零点确认。
- 天空 DM4310 使用 CAN1、ID 2，在常规天空模式用 CH5 切换转出和回位。MIT 在运动和保持时都使用 `0.26 + 1.23 × cos(反馈角度)` N·m 的空载前馈，水平位为电机零点，前馈计算角度限制在 0°～90°。参数位于 `Arm_control.h`。
- `ground_init()`：配置并使能 MIT 模式的 DM4340P，返回 `BSP_CAN_OK` 后开始控制；配置等待共 15 ms。
- `sky_grip(speed)` 的正值为夹取速度幅值，单位为输出轴 rad/s。负值张开确认零点，0 输出零电流。
- `sky_grip_confirm_zero()` 周期控制夹爪张开，张开方向的电流连续过阈值时记录机械零点并停止。`sky_release()` 可用于调试时启动张开并确认零点。
- `ground_grip(speed)` 的正数为向 −1.2 rad 夹取的速度，负数触发松开，0 失能停止并解除夹取停止锁定。
- `ground_release()` 按 3 rad/s 推进至 `GROUND_ZERO`（1.35 rad），到达后保持张开。
- 常规控制在反馈扭矩绝对值持续超限后清零输出并锁定当前开合方向。大地夹爪的阈值为 6.5 N·m、确认时间为 200 ms，球夹爪的阈值为 5 N·m、确认时间为 100 ms。

外部先调用 `DJI_Motor_InitBus(MOTOR_DJI_CAN)` 和 `DM_Motor_InitBus(MOTOR_DM_CAN)` 注册反馈，再启动两路 CAN，
最后调用对应夹爪初始化。控制函数由同一任务或裸机循环每 1~5 ms 调用。
停止后再次给大地夹爪非零速度，会重新使能；配置流程只在 `ground_init()` 执行。

天空 M2006 的 C610 使用 CAN2、ID 6。大地夹爪使用 CAN1，`GROUND_ID` 为 `0x01`。

首次用 CH9 请求夹取后，夹爪先以输出轴 `+35 rpm` 向张开端运动以确认零点。C610 张开方向的转矩电流连续超过 3.5 A 达 100 ms 时，记录确认帧的累计编码值为机械零点并输出零电流。零点确认后，夹取以 `−35 rpm` 运行，行程相对该零点计算。

夹取行程在 `(-1862744, 0]` 内且转矩电流绝对值超过 3.5 A 达 300 ms 时，速度环继续夹紧，电流限幅降为 2.5 A。累计编码差降到 `−1862744` 时锁定零电流，下次将 CH9 拨入第 3 档时重新张开确认零点。

大地模式第一次把 CH8 拨入高档，一级升到 3.5 rad，反馈进入 ±0.2 rad 后张开夹爪。开始张开后，离开高档再拨入高档即可收回，夹爪先合到 0 rad，反馈进入 ±0.05 rad 后一级下降到 0 rad。大地夹爪使用 MIT 位置控制，张开 1.35 rad，夹取 −1.2 rad，开合轨迹速度 3 rad/s。Kp 固定为 100，Kd 固定为 5，前馈扭矩为 0。反馈暂时超时或异常时清零输出，有效反馈恢复后从当前位置继续原动作。过扭矩时锁定当前方向。保护参数和上板注意事项见[大地夹爪参数](Dos/机械臂参数清单.md#大地夹爪)。

夹爪、抬升文件已按原文件名集中到 `User/test/`，参数分别保留在模块头文件和初始化函数中，源码继续通过 `User/CMakeLists.txt` 编入固件。
`test.h` 汇总调试接口。F407 常规主循环调用 `ground_pickup_run()`。遥控固件通过 `test_run()` 调用 `remote_run()`，按所选模式控制夹爪。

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

### 串口烧录和构建目录

安装 Robocon 固件烧录扩展后，日常从 VS Code 左侧的 **固件烧录** 面板操作。
展开 F407 或 H723，按用途选程序，再预览、生成 HEX 或选择串口／DAPLink 烧录。
列表来自本仓库的 CMake 预设，验证编译的文件不会进入列表。扩展源码及打包方式见
[固件烧录扩展说明](tools/firmware-panel/README.md)。

在 VS Code 通过 **CMake: Select Configure Preset** 按板子和用途选择预设。
可先运行 **固件: 预览当前预设**，查看实际配置的板子、用途及烧录路径。预览只配置工程，
无需连接板子。确认后运行 **Tasks: Run Task → UART: Flash**。
任务读取该预设的构建目录，构建 `serial-hex`，从该次链接的 ELF 生成同目录下的
`serial-flash.hex`，再把路径传给 `stm32flash` 写入和校验。编译或转换失败时任务停止。
需要让 VS Code 能在 PATH 中找到 `stm32flash`。这个任务直接调用命令行工具。

继续使用 SerialFlash 扩展时，可先选预设并运行 **UART: Build HEX**，然后重新打开扩展的
**Select Firmware**。列表只显示正式预设目录直接生成的 `serial-flash.hex`。扩展会保留你手动
选中的文件，切换 CMake 预设后需要重新选择。日常用 **UART: Flash** 时只选择一次预设。

串口按实际连接选择，当前工作区常用 `/dev/ttyUSB0`。默认使用 `manual`，
烧录前手动将板子复位到系统 Bootloader，结束后恢复 BOOT0 再复位。
`ch340c` 使用 RTS/DTR 控制 BOOT0 和复位，适用于原 SerialFlash 的
`dtr-low-rts-high` 接线，首次使用时需验证板上的实际电平和时序。

| 用途 | 目录示例 |
| --- | --- |
| 日常板上固件 | `build/f407-debug/`、`build/h723-debug/` |
| 专用上板测试 | `build/f407-pump-test/`、`build/f407-hc04-tuning/` |
| AI 临时交叉编译 | `build/ai/f407-pump-test/<本次目录>/` |
| 电脑端自动测试 | `build/host-tests/<板子>/` |

AI 验证时可用 `-B` 把同一个预设构建到临时目录。两个烧录入口都拒绝从
`build/ai/` 写板，该目录可用于 `--dry-run` 核对命令。需要上板时，
在 VS Code 选择相同的预设并运行对应的烧录任务，任务会在正式目录重新构建。

```bash
mkdir -p build/ai/f407-pump-test
ai_build=$(mktemp -d build/ai/f407-pump-test/check.XXXXXX)
cmake --preset f407-pump-test -B "$ai_build" &&
    cmake --build "$ai_build" --target serial-hex
python3 tools/flash.py --build-dir "$ai_build" --serial-port /dev/ttyUSB0 --dry-run
```

下载脚本的电脑端检查：

```bash
python3 -m unittest discover -s tests -p test_flash.py
```
