# 复现检查与验证范围

[首页](../README.md) · [实车复测表](bring-up.md) · [构建指南](../firmware/README.md)

## 不接车也能运行的测试

在仓库根目录执行，第一条只需要 Python 3.8 或更高版本的标准库。Windows 如果没有 `python` 命令，可使用 `py -3`。

```sh
python -B tools/verify.py
python -B tools/tests/check_vision_link.py
```

- [第一条](../tools/verify.py)检查 Markdown 相对路径、图示 XML、CCS 工程清单和 Python 语法。按板级参数重新计算连杆几何，逐项对比查表数据，再用 EDA 导出包核对 BOM、焊盘和预览，最后运行相机离线测试。
- [第二条](../tools/tests/check_vision_link.py)还需电脑端 C 编译器，可用 GCC、Clang 或 Zig。自动从 PATH 选择，或用环境变量 `CC` 指定可执行文件路径。它在系统临时目录编译 [C 接收测试](../tools/tests/vision_receiver.c)和真实的 [vision_protocol.c](../firmware/middleware/vision_protocol.c)，输入由 [serial_uart.py](../vision/serial_uart.py) 生成的字节。测试替代了物理串口。
- 主控编译另按[固件构建指南](../firmware/README.md)运行 `build_check.ps1`。不需要先导入 CCS 工作区。

## 本版检查记录

| 检查项 | 结果与范围 |
| --- | --- |
| CCS 工程 | 5 个 XML 文件可解析，工程描述含 81 个输入文件。补齐了 Q2 源文件和头文件 |
| 主控编译与链接 | Windows PowerShell 5.1 与 PowerShell 7 下通过。MSPM0 SDK 2.11.00.07、SysConfig 1.28.0、TI Arm Clang 5.1.1.LTS，以警告视为错误的选项编译 37 个项目 C 源、生成配置及启动代码并链接 |
| 几何 | 从 −5° 到 +5°，101 项脉冲数据与独立计算逐项相同，0° 对应 −9125 |
| 视觉 | 核对 `main.py` → `newbee.mud` → `newbee.cvimodel` 的文件名、输入格式、检测类别和文件校验值。三组离线测试通过。跨端测试覆盖正负号、漏检与有效零点、序号回绕与跳号、错误 CRC、损坏帧尾、150 / 151 ms 新鲜度边界和恢复 |
| PCB | 离线读取专业版工程，35 个位号合并为 21 项，310 个焊盘。核对板卡信号与固件引脚，重新生成的两表和三图与仓库一致 |
| Windows 调试工具 | 七个串口面板脚本通过 PowerShell 语法解析。未接入无线模块采样 |

## 仍需在设备上确认

- CCS 图形界面导入、目标调试器连接、烧录、启动调平及 IMU 校准。
- EDA 实际导入、DRC、铺铜与生产文件、元件替代和装配后的通断及电压。
- 相机固件版本、模型推理、实物标定、串口吞吐量、推流与录像回放。
- MATLAB 重新生成查表文件的过程、运动方向、连杆行程，以及六项任务的实车成绩。实车测量请按[复测表](bring-up.md)保存视频和数据。

## 版本选择

本版以主控工作目录的六问程序为准，保留接收视觉 X 后取反的行为。固件整理针对注释、格式、编译清单和构建路径，未重新整定控制参数。硬件使用原始 V1.0 导出包。排除了调试日志、历史压缩包、生成文件、其他方案、SDK 和个人资料。

相机使用 [Jerryfish6567 的视觉版本 `ac1aa3e`](https://github.com/Jerryfish6567/26-H-/tree/ac1aa3eff5131d7a15ca6f9c9e445fb0ce8fe411)。与上一版整车资料相比，更新了模型路径及配套权重。图传默认关闭，热点口令由设备本地配置。详见[视觉适配说明](../vision/README.md)。模型更新后仍需在实际照明和安装角度下复测识别效果。
