# 阅读控制代码

[首页](../README.md) · [实车操作](bring-up.md) · [调试工具](../tools/README.md)

![赛道与侧视机构](system.svg)

## 沿着一次控制更新读

从 [main.c](../firmware/app/main.c) 的 `while` 循环开始。工程是裸机协作式调度，主循环按毫秒补做任务。落后超过 50 ms 时重置时基和编码器基线。以下是计划调度周期，实车负载会影响执行时间。

| 周期 | 读哪些文件 | 跟踪哪些量 |
| --- | --- | --- |
| 1 ms | [app.c](../firmware/app/app.c) → [app_input.c](../firmware/app/app_input.c) | 处理步进状态、按键、调平和校准。将 UART3 收到的字节交给 [VisionProtocol_PushByte](../firmware/middleware/vision_protocol.c)，维护最新位置和帧龄 |
| 10 ms | [app_control.c](../firmware/app/app_control.c) → 各任务状态机 | 编码器增量换算轮速和里程，读取 IMU，再按当前模式更新两个轮子的目标及摆杆角 |
| 50 ms | [app_display.c](../firmware/app/app_display.c) | 把模式状态、时间、角度、故障信息送到 OLED，显示值带 `X100` 时除以 100 |

[menu_ui.c](../firmware/app/menu_ui.c) 决定菜单可见项目，[app_input.c](../firmware/app/app_input.c) 决定按键在当前模式下能做什么。[app_state.h](../firmware/app/app_state.h) 集中定义共享状态。`control/` 保留了原工程的底盘控制模块，`middleware/` 存放球控、循迹、协议和参数服务，`drivers/` 与 `bsp/` 管理设备和板级资源。

## 底盘如何沿线跑

1. [BoardIO_LineBits](../firmware/bsp/board_io.c) 将低电平转成命中位。[line_control.c](../firmware/middleware/line_control.c) 取 S2 / S3 决定横向误差，结合滤波和弯道判定生成目标角速度。S0 / S5 是标线输入。Q2 关闭了循迹模块自己的终点识别。
2. [YawControl_UpdateRate](../firmware/control/yaw_control.c) 比较目标角速度与陀螺仪实测值，产生左右差速量。弯道降速和目标角速度变化率都有限制。
3. [速度环](../firmware/control/speed_control.c) 以[编码器换算的轮速](../firmware/control/chassis.c)为反馈，控制左右轮输出。轮径不同会改变里程估计，进而改变进入直道加速段和判定 B 点的时机。
4. Q2 的起步条件和计时在 [app_q2_fast.c](../firmware/app/app_q2_fast.c)。[app_control.c](../firmware/app/app_control.c) 给两段直道的前 1000 mm 设 450 mm/s 基准，其余段以 350 mm/s 为基准，实际目标还受加速、弯道和限速逻辑影响。末段航向累计 330° 限速至 150 mm/s，345° 请求停车。

## 静止时如何把球从一端送到另一端

[Q3 状态机](../firmware/app/app_ball_test.c)先将目标设为 +50 mm，再切到 −50 mm。[BallControl_Update](../firmware/middleware/ball_control.c) 在收到新的有效样本时才更新球的位置和速度，采样间隔来自相邻样本时间。控制任务每 10 ms 运行一次，并不意味着相机有 100 FPS。

以钢球静止在中心、目标在电机端为例。误差为正，控制器希望球获得向电机端的正速度。正的水管角使钢球往固定端滚，所以控制器先给负角。球接近目标时，允许的接近速度下降，速度反馈让摆杆提前制动。代码还处理了静摩擦补偿、接近目标时的保持和卡滞脱困。

- 视觉标定在 [ball_position.py](../vision/ball_position.py)，默认相机位置为 `(像素横坐标 − 170) × 10 / 15`，主控解码时取相反数。
- 当协议帧龄超过 150 ms，旧样本失去新鲜性。Q3 连续 500 ms 没有新有效球位时会进入视觉故障。漏检和位置为零要分开判断。
- Q3 单车负端补偿 `BOARD_BALL_Q3_NEGATIVE_BALANCE_BIAS_DEG` 默认 +0.20°，切到 −50 mm 后叠加。应根据自己的机构测量。源码保留 `AppBallTest_AdjustZero` 接口，当前按键分支没有调用它。

## 车动起来后如何保持平衡

Q4、Q5、Q6 共用 [app_q4_balance.c](../firmware/app/app_q4_balance.c)。按以下顺序看函数，可以追踪一次加速如何影响摆杆。

| 函数 | 作用 |
| --- | --- |
| `q4_ball_target_x` | Q4 / Q5 起步目标 −2 mm，加速 2 s 后用 1 s 回到 0。Q6 始终保持捕获的目标 |
| `ready_conditions_met` | 检查视觉、IMU、步进状态和是否看见线。Q4 / Q5 在目标 ±3 mm、速度绝对值 ≤ 15 mm/s、目标角在 ±0.30° 内持续 300 ms 后就绪。Q6 用 ±3 mm、≤ 2 mm/s、500 ms，省去目标角近零限制 |
| `update_motion_profile` | 以五次 S 曲线起步，2 s 升至 250 mm/s。巡航时记录过点时间，故障减速使用单独的曲线 |
| `update_line_and_motors` | 根据循迹状态修正巡航基准速度，产生左右轮命令 |
| `update_planned_acceleration` | 相邻两次计划速度之差除以 0.01 s，得到 mm/s² |
| `update_pipe_control` | [前馈](../firmware/middleware/pendulum_feedforward.c)输入为计划加速度除以 9806.65，方向系数 +1，增益 0.90，前馈限幅 ±2°。叠加视觉反馈与机械偏置，总角限幅 ±5°，按 0.1° 量化 |

例如计划速度一次从 100 增到 101 mm/s，计划加速度就是 100 mm/s²，前馈模块输入约 0.0102 g。滤波、死区和变化率限制会进一步改变输出。单独的 [ACCEL FF 测试](../firmware/app/app_pendulum_test.c)使用 IMU 加速度和独立增益。分析行驶数据时先看计划加速度和前馈角两列。

Q4 通过两轮绝对位移的平均值估算 1500 mm。Q5 / Q6 通过相对起步的累计航向达到 345° 估算过 A。两种判据都受装配与场地影响。代码复用 `q4_passed_b` 标志，Q5 / Q6 用它表示过 A。确认键发车后直接进入加速，过点只锁存时间，不能用计时值停止变化判断电机已停止。

## 从角度到电机脉冲

[board_config.h](../firmware/bsp/board_config.h) 给出机构几何，单位为 mm。以电机轴为原点，向右为水平正方向，向上为竖直正方向。此处坐标系描述连杆几何，钢球读数 X 另以摆杆中点为原点、向电机端为正。

| 模型量 | 默认值 | 复刻时如何量 |
| --- | ---: | --- |
| 固定铰点 | (247, 58) | 从电机轴心量到固定铰轴的水平、竖直偏距 |
| 摆杆有效长度 | 286 | 固定铰点到驱动端偏置杆基点的中心距，不能直接套入 250 mm 管材长度 |
| 偏置杆 | 21 | 垂直于摆杆，从基点量到连杆铰点 |
| 曲柄 / 连杆 | 39 / 36 | 每根杆两铰轴的中心距 |
| 机械起点 | −7.91° | 脉冲计数零点对应的装配姿态。上电时软件假定机构已经在该位置 |

[几何解算](../firmware/middleware/pendulum_kinematics.c)通过两圆交点求曲柄角，取原车装配分支。与起始曲柄角之差折叠到 ±180° 后，乘以 51200 / 360 换成脉冲。[查表文件](../firmware/middleware/pendulum_lut.c)从 −5° 到 +5° 每 0.1° 一项，默认水平位为 **−9125 脉冲**。步进方向还受 `BOARD_X42_DIR_INVERTED` 影响。

改机构时先让 [MATLAB 生成器](../tools/PENDULUM/generate_pendulum_lut.m)顶部参数和板级配置一致，核对角度可达性与装配分支，再生成查表文件。生成器会写入固件目录，请先保存改动。运行[离线检查](validation.md)比较全部 101 项后重新构建。查表一致只说明几何模型与文件吻合，仍要测实物起点、间隙和水平误差。
