# Windows 串口调试与标定

[首页](../README.md) · [接线](../hardware/README.md) · [复现顺序](../docs/bring-up.md) · [离线自检](../docs/validation.md)

## 选对调试页

> 进入 `LINE BALANCE` 或由电脑发出 `LINE BAL` 时，底盘会直接启动循迹。先确认测试场地和停止方式。使用 `PID TUNE` 时，在选择页选中 `STRAIGHT` 或 `YAW +90` 后按 OK 进入测试页，才会开始发送遥测。

1. 无线模块接 H7（丝印 U0、UART2），电脑接配套接收器。先关掉占用该 COM 口的串口工具。USB 连接调试器产生的串口未必是这个端口。
2. 选择下表对应的模式和工具，在 Windows 双击对应目录的 `start_…_dashboard.bat`，按提示选串口。也可在仓库根目录按下方命令传入端口。仅运行自己已审阅的脚本。
3. 确认帧数增加、Actual Hz 接近期望频率，留意 Invalid 和 Resync。日志写到各工具的 `logs/`。按车上 BACK 退出动作后再关闭工具，关闭串口窗口不会代替停机操作。

| 车上页面 | Windows 工具 | 帧格式 | 优先观察 |
| --- | --- | --- | --- |
| IMU STREAM | [IMU](IMU/start_imu_dashboard.bat) | 8 路，采样成功时最高约 100 Hz | 静止漂移、顺时针转动时的航向符号 |
| PID TUNE | [PID](PID/start_pid_dashboard.bat) | 8 路，25 Hz | 速度目标、左右轮速、转向差速 |
| Q2 FAST LAP / LINE BALANCE | [LINE](LINE/start_line_dashboard.bat) | 8 路，25 Hz | 传感器位、角速度目标和实测值 |
| ACCEL FF | [PENDULUM](PENDULUM/start_pendulum_dashboard.bat) | 8 路，25 Hz | IMU 加速度、估计管角和目标管角 |
| Q3 BALL +/-5 | [BALL](BALL/start_ball_dashboard.bat) | 8 路，25 Hz | 目标与实际 X、球速、角度、结果码 |
| Q4 A-B BALL / Q5 LAP BALL | [Q4](Q4/start_q4_dashboard.bat) | 23 路，25 Hz | 计划加速度、前馈角、反馈角和行驶状态 |
| Q6 ANY BALL | [Q6](Q6/start_q6_dashboard.bat) | 27 路，25 Hz | Q4 全部字段，另加采样阶段、目标 X、误差和水平偏置 |

```powershell
.\tools\Q4\q4_dashboard.ps1 -ComPort COM7 -BaudRate 115200
```

请把示例中的 COM7 换成实际端口。PID 和 LINE 工具能发送控制指令，调试时先固定车体。Q2 的 `LINE FAST` 命令进入待发车页，还要在车上确认。保存参数前停止动作。主控从 Flash 载入过往参数，同样的固件可能因存储值不同而表现不同，见[参数加载与保存](../firmware/middleware/params.c)。

## 从一份日志查问题

无线口为 115200 8N1，使用 JustFloat，小端 float32 载荷后跟 `00 00 80 7F`。8、23、27 路分别为 36、96、112 字节。逐通道顺序见 [telemetry.c](../firmware/middleware/telemetry.c)。控制任务每 10 ms 执行一次，通常每四次才发一帧。PC 日志的 `sequence` 是接收计数，阶段看 `stage_code`，Q6 另看 `q6_phase_code`。相机 UART3 使用[另一种 10 字节协议](../vision/README.md)。

- **接不到帧**　先确认串口和车上模式一致。用 8 路工具接 Q6 会无法正确解帧。若只有偶发丢帧，比较实际频率、错误数和 `uart_tx_dropped_bytes`。
- **起步球偏得快**　把 `planned_accel_mm_s2`、`feedforward_angle_deg`、`feedback_angle_deg`、`ball_x` 放在同一时间轴。先用静止测试排除视觉方向与水平偏差，再核对加速度补偿的方向。
- **入弯摆动大**　比较 `target_yaw_rate_dps`、`actual_yaw_rate_dps` 和左右轮速。转向目标自身抖动时先查安装高度和黑线阈值。目标平滑但执行滞后时再检查轮速与角速度环。
- **过点后时间不变**　Q4 / Q5 / Q6 的 CSV 列 `elapsed_or_pass_s` 会锁存过点时刻。分析过点后的运动请用日志时间戳。车辆仍可能处于巡航阶段。

## 修改连杆时

原车查表已随固件提供，正常编译不需要 MATLAB。在改动机构几何、步进细分或起点后，检查[运动学约定](../docs/control.md)和 [generate_pendulum_lut.m](PENDULUM/generate_pendulum_lut.m) 顶部参数。执行生成器会覆盖 `firmware/middleware/pendulum_lut.c` 和 `.h`，并绘制角度、脉冲曲线。重新构建前先运行 [verify.py](verify.py) 验证数据。
