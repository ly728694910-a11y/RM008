# STM32 GCC 工程构建标准

适用于 Windows 下由 STM32CubeMX 生成的 STM32 裸机工程。以本目录的 `RM_007` 为示例，构建方式与 `RM_008_GCC` 一致，使用 ARM GCC、CMake 和 Ninja。

## 1. 准备工具链

- 安装 **Arm GNU Toolchain** 的 `arm-none-eabi` 工具链、**CMake 3.22 或更新版本**和 **Ninja**。将这些工具加入 Windows `PATH`，方便在新电脑上复用。
- 如果 ARM GCC 未加入 `PATH`，可以将 `ARM_GCC_BIN` 设为工具链的 `bin` 目录，或在运行脚本时传入 `-GccBin '工具链的 bin 目录'`。本机脚本也会尝试 `%LOCALAPPDATA%\ArmGNU\bin`。
- 在验收记录中注明实际使用的工具版本。当前基线已用 ARM GCC 14.3.1、CMake 3.25.0、Ninja 1.10.2 验证。

## 2. 新建或迁移工程

1. 在 STM32CubeMX 中确认工程名称、芯片型号、时钟和外设。在 **Project Manager → Toolchain / IDE** 选择 **CMake**，编译器选择 **GCC**，然后执行 **Generate Code**。
2. 以新工程生成的 `.ioc`、`Core/`、`Drivers/`、启动汇编和链接脚本为基础。核对芯片宏、启动文件、Flash 和 RAM 配置，以及 Cortex 内核、FPU 和浮点 ABI。对于本工程的 STM32F427IIH6，对应 `STM32F427xx`、`cortex-m4`、`fpv4-sp-d16` 和 `hard`。
3. 复用 [CMakePresets.json](CMakePresets.json) 的 Ninja、Debug 和 Release 配置。底层工具链文件以新工程生成的版本为基础，对照 [gcc-arm-none-eabi.cmake](cmake/gcc-arm-none-eabi.cmake) 检查芯片选项、链接脚本及优化等级。当前基线为 Debug `-O0 -g3`、Release `-Os -g0`。
4. 参照 [CMakeLists.txt](CMakeLists.txt) 在链接后调用 `CMAKE_OBJCOPY` 生成 `.hex` 和 `.bin`，并将两者声明为构建副产物。把链接脚本加入 `LINK_DEPENDS`，使修改脚本后能自动重新链接。外设和 HAL 源文件列表按新工程生成结果维护，项目自己的源文件加入顶层 CMake 配置。
5. 将 [build.ps1](build.ps1) 放在与 `CMakeLists.txt` 相同的目录。复用到新工程时，把脚本中产物文件名的 `RM_007` 更新为新工程的 CMake 目标名。保留默认 Release、Debug 参数和 `-Clean` 清理重编的行为。

重新执行 **Generate Code** 前，先保存当前版本。业务逻辑放在自有源文件或 CubeMX 的 `USER CODE` 区块中。生成后检查构建配置和业务代码的差异，再执行下方验收。

## 3. 日常编译命令

在工程根目录打开 PowerShell。

```powershell
.\build.ps1                   # 增量编译 Release
.\build.ps1 Debug             # 增量编译 Debug
.\build.ps1 --clean           # 清理并重编 Release
.\build.ps1 Debug -Clean      # 清理并重编 Debug
```

`-Clean` 清理当前配置的构建产物。更换编译器、Ninja 路径或移动工程后，如果 CMake 提示缓存中的路径不一致，将受影响的 `build/Debug` 或 `build/Release` 目录移到项目外，再重新运行脚本，让 CMake 建立新缓存。未修改源码时，`ninja: no work to do.` 表示增量检查通过。

## 4. 产物和验收

| 配置 | 输出目录 | 检查内容 |
| --- | --- | --- |
| Release | `build/Release/` | 同名 `.elf`、`.hex`、`.bin` 和 `.map` |
| Debug | `build/Debug/` | 同名 `.elf`、`.hex`、`.bin` 和 `.map` |

- 首次迁移或修改构建配置后，分别执行 Release 和 Debug 的清理重编。确认命令成功、产物非空、链接输出中的 Flash 和 RAM 用量符合目标芯片容量。
- 再跑一次增量构建，确认可以复用产物。清理其中一个配置时，检查另一个配置的产物仍可使用。
- 保留 `.ioc`、构建脚本、CMake 配置、启动文件和链接脚本。普通源码归档可排除 `build/` 缓存。需要交付固件时，单独记录固件版本、配置和输出路径。
- 实板烧录单独记录。对于 `RM_007`，验收项为上电后板载红灯常亮。当前基线已验证 Debug 和 Release 编译及清理重编，CubeMX 重新生成和实板点灯仍待验证。
