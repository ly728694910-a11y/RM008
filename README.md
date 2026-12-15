# RM008 双腿轨迹控制

基于 STM32F427、FreeRTOS 和 CAN1。一个电机任务每 4 ms 更新四个关节，先用 11 秒从机械零位过渡到轨迹首点，再沿足端轨迹往返运动。

| 关节 | 左腿电机 ID | 右腿电机 ID |
| --- | --- | --- |
| α | 2 | 3 |
| β | 1 | 5 |

## 编译

安装 Arm GNU 工具链、CMake 和 Ninja，在工程根目录用 PowerShell 运行 `.\build.ps1 Release -Clean`。固件输出到 `build/Release/RM_007.hex`，工程名沿用 RM_007。

## 启动与调试

遥控接收器通过 USART2 接入（PD6 接收，115200 8N1）。[接收代码](BSP/Src/bsp_rc.c) 使用 DMA 和空闲中断接收 12 字节帧。调试时可查看有效帧数 `g_rc.frames` 和校验错误数 `g_rc.crc_errors`。

[电机任务](App/Src/motor_ctrl.c) 由遥控器第一杆启动。上电后会使能电机并发送零扭矩，机构可能下落。请先支撑机身，清空运动范围，并将两腿摆到机械零位（α ≈ −152.23°，β ≈ −20.80°）。程序以启动时的编码器读数为基准，不会自动寻找机械零位。

四台电机反馈正常后，先拨下第一杆（`g_rc.buttons_u & 0x10` 非零），摆好零位后推上启动双腿。拨下或超过 300 ms 没有有效遥控帧时撤扭。上电或恢复通信时若第一杆已推上，不会自行启动。每次重启轨迹前都要拨下并重新摆回机械零位。调试器可观察 `g_left_path_run`，写 0 可撤扭。

观察 `g_path_stage` 查看阶段，`g_path_cycles` 查看往返次数。故障码 `g_path_fault` 为 1 表示运行条件失效，2 表示跟踪误差或速度超限，3 表示阶段超时，4 表示 CAN 发送失败。

## 仿真

在 MATLAB 中进入 [matlab_code](matlab_code)，运行 `LeftLegStartup` 查看初始姿态，运行 `LeftLegAnimation` 查看左腿动画。固件使用的关节角度表见 [left_foot_path.h](App/Inc/left_foot_path.h)。
