# RM008 双腿轨迹控制

基于 STM32F427、FreeRTOS 和 CAN1。一个电机任务每 4 ms 更新四个关节，先用 11 秒从机械零位过渡到轨迹首点，再沿足端轨迹往返运动。

| 关节 | 左腿电机 ID | 右腿电机 ID |
| --- | --- | --- |
| α | 2 | 3 |
| β | 1 | 5 |

## 编译

安装 Arm GNU 工具链、CMake 和 Ninja，在工程根目录用 PowerShell 运行 `.\build.ps1 Release -Clean`。固件输出到 `build/Release/RM_007.hex`，工程名沿用 RM_007。

## 启动与调试

[电机任务](App/Src/motor_ctrl.c) 默认手动启动（`LEFT_PATH_AUTO_START = 0U`）。上电后会使能电机并发送零扭矩，机构可能下落。请先支撑机身，清空运动范围，并将两腿摆到机械零位（α ≈ −152.23°，β ≈ −20.80°）。程序以启动时的编码器读数为基准，不会自动寻找机械零位。

四台电机反馈正常后，在调试器中将 `g_left_path_run` 置 1 启动双腿，置 0 撤扭。再次启动前需重新摆回机械零位。若将宏改为 `1U` 并重新编译，反馈就绪后会自动启动一次。

观察 `g_path_stage` 查看阶段，`g_path_cycles` 查看往返次数。故障码 `g_path_fault` 为 1 表示运行条件失效，2 表示跟踪误差或速度超限，3 表示阶段超时，4 表示 CAN 发送失败。

## 仿真

在 MATLAB 中进入 [matlab_code](matlab_code)，运行 `LeftLegStartup` 查看初始姿态，运行 `LeftLegAnimation` 查看左腿动画。固件使用的关节角度表见 [left_foot_path.h](App/Inc/left_foot_path.h)。
