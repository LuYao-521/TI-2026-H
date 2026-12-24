# 车载平衡滚球运动控制系统

**2026 年 TI 杯全国大学生电子设计竞赛 · 辽宁赛区 H 题 · 省级一等奖**

**项目作者**　[LuYao-521](https://github.com/LuYao-521) · [Jerryfish6567](https://github.com/Jerryfish6567)（视觉部分）　｜　[视觉原仓库](https://github.com/Jerryfish6567/26-H-)

**[▶ 观看实车演示](https://cdn.jsdelivr.net/gh/LuYao-521/TI-2026-H@e7dc033ca31e8415eb5ce89b1bc52d1584672d82/docs/media/car26-demo.mp4)**　32 秒 · 1080p · 现场原声　｜　[下载原片（MP4，17.2 MiB）](https://github.com/LuYao-521/TI-2026-H/raw/refs/heads/main/docs/media/car26-demo.mp4)

https://github.com/user-attachments/assets/baac2dd4-e4c6-4a52-a89d-61ce3100be52

小车沿黑线顺时针跑一圈，车上的钢球要留在指定刻度附近。MaixCAM Pro 测球的位置，MSPM0G3507 同时控制两台底盘电机和一套步进电机连杆机构。起步时，主控根据计划加速度提前调整摆杆，再用相机测到的偏差修正倾角。

[从零复现](docs/bring-up.md) · [PCB 与接线](hardware/README.md) · [固件构建](firmware/README.md) · [相机与模型](vision/README.md) · [控制原理](docs/control.md) · [调试工具](tools/README.md)

![赛道尺寸、钢球位置与摆杆机构](docs/system.svg)

## 先跑通哪一部分

| 手头的设备 | 先做什么 | 看到什么算通过 |
| --- | --- | --- |
| 只有电脑 | [离线检查](docs/validation.md)，再看[带位号的 PCB 图](hardware/pinout.svg)和[原理图](hardware/schematic.webp) | 能复算摆杆查表数据，核对 PCB、模型和串口测试帧 |
| 准备做板 | 下载[嘉立创 EDA 专业版工程](hardware/TI_pcb_V1.0.epro2)，核对 [BOM](hardware/bom.csv) 与[焊盘网络](hardware/pads.csv) | 逐个确认模块型号、供电和针序，再导出生产文件 |
| 手里有主板和相机 | [编译主控](firmware/README.md)，[部署视觉程序](vision/README.md)，在调试菜单进入 `VISION UART` | 球放中心读数约 0，往电机端移动 5 cm 约 +50，往固定端约 −50 |
| 已组好整车 | 先试静止控球和单独循迹，再按[实车检查表](docs/bring-up.md)联调 | 先辨认正负方向，再比较过线时间、停车位置和球的最大偏差 |

> **第一次上电前**请架空驱动轮、留出连杆行程。固件上电约 1 秒会主动调平。PCB 右下角丝印 **U0 / U1 / U2** 依次接 **无线串口 / 相机 / X42S**，对应主控 UART2 / UART3 / UART1。按[位号和针序](hardware/README.md)接线。
>
> **Q4、Q5、Q6 过点只记时，车辆会继续行驶。** 在有足够空间的场地测试，按 BACK 请求停止并退出。松开 BACK 后摆杆可能自动回水平。

## 六项任务对应源码

表中时间与误差是赛题要求。获奖等级对应参赛作品，复刻车辆的实际表现需另行测量。

| 项目 | 赛题目标 | 操作入口 | 核心实现 |
| --- | --- | --- | --- |
| Q1 图传 | 实时观察、完整记录并回放钢球运动 | 相机上启用 RTSP，接收端录像 | [相机主程序](vision/main.py) · [图传](vision/hotspot_rtsp.py) |
| Q2 快速循迹 | 20 s 内回到 A，停车偏差 ≤ 2 cm | `Q2 FAST LAP` | [发车与计时](firmware/app/app_q2_fast.c) · [减速与停车](firmware/app/app_control.c) |
| Q3 静止移球 | 5 s 内从中心到 +5 cm，再到 −5 cm，端点误差 ≤ 1 cm | `Q3 BALL +/-5` | [阶段切换](firmware/app/app_ball_test.c) · [球控算法](firmware/middleware/ball_control.c) |
| Q4 直道平衡 | 8 s 内由 A 过 B，中心误差 ≤ 1 cm | `Q4 A-B BALL` | [速度规划及前馈](firmware/app/app_q4_balance.c) |
| Q5 整圈平衡 | 30 s 内绕行过 A，中心误差 ≤ 1 cm | `Q5 LAP BALL` | [共用行驶控制](firmware/app/app_q4_balance.c) · [循迹](firmware/middleware/line_control.c) |
| Q6 任意位置 | 30 s 内绕行过 A，指定位置误差 ≤ 1 cm | `Q6 ANY BALL` | [目标采样与保持](firmware/app/app_q4_balance.c) |

## 版本与使用范围

- 主控采用六问可调工作版，保留[接收时对视觉 X 取反](firmware/middleware/vision_protocol.c)的约定。更换镜头朝向后先做三点校准。
- 视觉部分采用 Jerryfish6567 的 [26-H- 版本 `ac1aa3e`](https://github.com/Jerryfish6567/26-H-/tree/ac1aa3eff5131d7a15ca6f9c9e445fb0ce8fe411)，配套 [newbee 模型](vision/models/ball/README.md)。热点凭据已移除，图传默认关闭。[启用方法](vision/README.md)包括电脑端录像命令。
- [验证记录](docs/validation.md)列出了已完成的检查和实物验收范围。机构图供装配和读代码参考，仓库未包含完整车架加工图和模型训练集。
- 自写代码使用 [MIT](LICENSES/MIT.txt)，原创 PCB 与文档使用 [CC BY 4.0](LICENSES/CC-BY-4.0.txt)。[模型单独说明](vision/models/ball/README.md) · [完整授权范围](LICENSE.md)。
