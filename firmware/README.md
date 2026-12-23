# MSPM0G3507 主控固件

主控负责差速底盘、循迹、摆杆和球的位置控制。这里是一个完整的 CCS 工程，入口在 [app/main.c](app/main.c)。仅检查能否编译时，直接运行下面的 PowerShell 脚本，无需接车。

> **上电约 1 秒后，固件会主动驱动摆杆调平。** 首次下载前先架空车轮，留出连杆运动空间，确认机构起始位置。上电时保持底盘静止，等待 IMU 校准。出现 `LEVEL FAIL` 后仍会开放菜单，先排查调平失败的原因再启动任务。

## 1. 准备工具

| 工具 | 工程使用的版本 | 路径识别方法 |
| --- | --- | --- |
| [Code Composer Studio](https://www.ti.com/tool/CCSTUDIO) | 21.0.0 | 取同时含 `tools`、`utils` 的 `ccs` 目录 |
| TI Arm Clang | 5.1.1.LTS | `tools/compiler/ti-cgt-armllvm_5.1.1.LTS/bin/tiarmclang.exe` |
| SysConfig | 1.28.0 | `utils/sysconfig_1.28.0/sysconfig_cli.bat` |
| [MSPM0 SDK](https://www.ti.com/tool/MSPM0-SDK) | 2.11.00.07 | 取同时含 `.metadata/product.json`、`source` 的目录 |

目标芯片为 MSPM0G3507，封装 LQFP-64。SDK 与工具链需单独安装。SDK 提供 DriverLib、CMSIS 和启动文件，SysConfig 根据 [config/framework.syscfg](config/framework.syscfg) 生成引脚配置和链接文件。

## 2. 选择构建方式

### 在 Windows 上用 PowerShell 检查

在本目录打开 PowerShell，按实际安装位置替换两个示例路径。

```powershell
.\build_check.ps1 -SdkRoot 'C:\ti\mspm0_sdk_2_11_00_07' -CcsRoot 'C:\ti\ccs\ccs'
```

也可以通过环境变量 `COM_TI_MSPM0_SDK_INSTALL_DIR` 和 `CCS_ROOT` 提供路径。[脚本](build_check.ps1) 每次执行 SysConfig，以 `-O2 -std=c11 -Wall -Wextra -Werror` 编译 37 个项目 C 文件、生成的配置和 SDK 启动代码，再完整链接。

- 终端出现 `PASS` 表示链接完成。烧录文件位于 `Debug/StandaloneBuild/car26.out`，内存分配见同目录的 `car26.map`。
- 若提示 `Missing build dependency`，按提示的缺失文件检查根目录和版本号。找不到 `ti_msp_dl_config.h` 时先检查 SysConfig 是否生成成功。
- `Debug/syscfg/` 是脚本生成目录。修改引脚应编辑 `config/framework.syscfg`，直接修改生成文件会在下次构建时丢失。

### 在 CCS 中导入与下载

1. 打开一个空工作区，让 CCS 识别以上 SDK、编译器和 SysConfig。
2. 两种入口工程同名，按调试器选一个即可。
   - **SEGGER J-Link** 用户可导入现有工程，选择本目录中 `.project` 所在文件夹。工程使用 [MSPM0G3507.ccxml](targetConfigs/MSPM0G3507.ccxml) 作为目标配置。
   - **XDS110** 用户可导入 [car26_mspm0g3507.projectspec](car26_mspm0g3507.projectspec) 创建独立工程副本。此后请在实际参与编译的副本中修改代码。
3. 选中 `car26_mspm0g3507`，以 `Debug` 配置构建，确认输出为 `Debug/car26_mspm0g3507.out`。CCS 直接在 `Debug/` 生成配置文件。源码树中的 `config/device_linker.cmd` 仅为兼容占位文件，真正的内存布局由 SysConfig 生成。
4. 确认目标器件和调试器与实物一致，再连接 SWD、下载并运行。命令行构建成功只验证编译和链接，接线、机构方向及闭环效果需要在实车上单独检查。

## 3. 先看传感器，再启动任务

主菜单下长按 **BACK 约 1 秒** 可切换比赛和调试菜单。用上下键选择，按 **OK** 进入，按 **BACK** 退出。运行中固件检测到 BACK 按下即请求底盘急停并停止步进脉冲。Q3–Q6 和 ACCEL FF 在松开 BACK 后还可能执行摆杆回水平动作。

1. 在 `X42 UART` 查看反馈。若一直显示 `UART WAIT` 或 `UART TIMEOUT`，先检查 UART1 接线和驱动器配置。
2. 在 `VISION UART` 移动小球。识别成功时应看到 `BALL VALID`，帧序号 `SEQ` 持续变化，`ERR` 不应持续增长。[视觉协议](middleware/vision_protocol.c) 对相机坐标取反，例如串口帧中的 X 为 +50，屏幕显示 −50。更换相机朝向后，先验证符号，再启用球控。
3. 先架空两轮，进入 `MOTOR ENC` 时初始命令为 100‰，进入 `SPEED LOOP` 时初始目标为 250 mm/s。两页都可能立即驱动电机。确认两轮和编码器方向，再检查循迹。轮径、轮距、编码器每圈计数及方向在 [bsp/board_config.h](bsp/board_config.h) 中设置，原车分别为 65 mm、169 mm、1560 计数/圈。

## 4. 读代码

[main.c](app/main.c) 以 1 ms 为时基。[app.c](app/app.c) 组织启动、按键和模式切换，[app_control.c](app/app_control.c) 每 10 ms 更新控制，[app_display.c](app/app_display.c) 每 50 ms 更新显示。各模式的按键处理见 [app_input.c](app/app_input.c)。

| 想跟踪的功能 | 从哪里开始 | 接着看 |
| --- | --- | --- |
| Q2 快速循迹 | [app_q2_fast.c](app/app_q2_fast.c) | [循迹](middleware/line_control.c)、[轮速控制](control/speed_control.c) |
| Q3 定点移球 | [app_ball_test.c](app/app_ball_test.c) | [视觉帧](middleware/vision_protocol.c)、[球控](middleware/ball_control.c) |
| Q4、Q5、Q6 行驶中控球 | [app_q4_balance.c](app/app_q4_balance.c) | [加速度前馈](middleware/pendulum_feedforward.c)、[摆杆查表](middleware/pendulum_lut.c) |
| 步进驱动与反馈 | [脉冲控制](drivers/x42_stepper.c) | [角度反馈](drivers/x42_feedback.c)、[板级定时器](bsp/x42_pulse_bsp.c) |
