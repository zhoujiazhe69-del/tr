# 底盘测试（临时）

测试通过后，麦轮解算迁入 `User/Control/Chassis/chassis_control.c`，本目录删除。

- `mecanum.c/h`：纯麦轮逆解，不依赖 HAL，可在 PC 上编译运行。
- `mecanum_test.c`：PC 断言，覆盖直行、横移、自转、斜向、叠加与 rpm 换算。
- `wheel_test.c/h`：逐轮点动。先填 `wheel_test_id[4]`（LF、RF、LB、RB），再在 `main.c` 取消 `Wheel_Test_Run()` 的注释，架起车后运行，看每个轮子的转向和反馈。

```bash
gcc -std=c99 -Wall -Wextra -Werror test/chassis/mecanum.c test/chassis/mecanum_test.c -lm -o /tmp/mecanum_test && /tmp/mecanum_test
```
