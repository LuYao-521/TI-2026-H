# MaixCAM Pro 钢球定位

**视觉作者**　[Jerryfish6567](https://github.com/Jerryfish6567) · [原仓库 26-H-](https://github.com/Jerryfish6567/26-H-) · [本版对应源码 `ac1aa3e`](https://github.com/Jerryfish6567/26-H-/tree/ac1aa3eff5131d7a15ca6f9c9e445fb0ce8fe411/Package_project)

[回到仓库首页](../README.md) · [硬件接线](../hardware/README.md) · [主控视觉解码](../firmware/middleware/vision_protocol.c)

相机负责找球和发送位置，MSPM0 负责闭环控制。初次联调先让底盘和摆杆保持静止，进入主控的 **VISION UART** 页面。移动钢球，确认中心接近 0、向电机端移动 5 cm 时接近 +50、向固定铰点端移动 5 cm 时接近 −50，再运行平衡任务。

## 1. 部署到相机

使用带摄像头和屏幕的 MaixCAM Pro，运行支持 `maix.nn.YOLO11`、`img.find_circles` 和 UART1 引脚映射的 [MaixPy](https://wiki.sipeed.com/maixpy/doc/zh/)。原工程没有记录确切固件版本。初次验证先保持热点和图传关闭。

1. 在设备上创建 `/root/models/ball/`，上传 [newbee.mud](models/ball/newbee.mud) 和 [newbee.cvimodel](models/ball/newbee.cvimodel)。`main.py` 加载 `/root/models/ball/newbee.mud`，描述文件再从同一目录加载权重。名称区分大小写，升级时请同时换用这两个文件。
2. 将 [main.py](main.py)、[ball_position.py](ball_position.py)、[serial_uart.py](serial_uart.py)、[hotspot_rtsp.py](hotspot_rtsp.py) 一起上传到同一程序目录，例如 `/root/ball/`。用 MaixPy 运行该目录里的 `main.py`，确保同目录模块可导入。
3. 屏幕应显示图像、运行时间和 AI 帧率。让钢球进入视野，确认球心出现白边红点。若模型加载失败，核对 `MODEL_PATH`、模型文件名和固件是否提供 `nn.YOLO11`。如果串口初始化报错，先检查 UART1 引脚占用。

| MaixCAM Pro | MSPM0G3507 | 用途 |
| --- | --- | --- |
| A19 / UART1 TX | PB3 / UART3 RX | 相机发送钢球数据，必接 |
| GND | GND | 信号共地 |
| A18 / UART1 RX | PB2 / UART3 TX | 预留回程，当前程序不读取 |

相机使用 `/dev/ttyS1`，主控使用 [SysConfig 的 VISION_UART](../firmware/config/framework.syscfg)，双方均为 **115200、8N1**。板上接口位置和供电接法请核对[硬件说明](../hardware/README.md)。

## 2. 校准钢球位置

[主程序](main.py)按模型输入尺寸采集图像，先用 YOLO11 找候选框，再在扩大的区域里找霍夫圆。取第一个通过筛选的圆心，按横向像素坐标换算位置，经过三帧中值滤波、零点滞回和取整后发送。

**注意坐标符号。** 相机向图像右侧为正，主控在 [vision_protocol.c](../firmware/middleware/vision_protocol.c) 中取反一次。[板级配置](../firmware/bsp/board_config.h)约定钢球向左侧电机驱动端为正。用屏幕上的 AI 图像标定，图传通道分辨率不同。

| 钢球位置示例 | AI 图像横坐标 px | 相机发送 X | 主控显示 X（mm） |
| --- | ---: | ---: | ---: |
| 电机端方向 5 cm | 95 | −50 | +50 |
| 中心 | 170 | 0 | 0 |
| 固定端方向 1 cm | 185 | +10 | −10 |
| 固定端方向 5 cm | 245 | +50 | −50 |

表中示例按默认标定且钢球静止计算。换相机支架、镜头或模型后，在 [ball_position.py](ball_position.py) 中调整以下参数。

1. 把球放在中心，取稳定的圆心横坐标写入 `AXIS_ORIGIN_PIXEL_X`。纵坐标不参与换算。需要读像素时，可在 `measure_ball_position()` 的 `center_x, center_y, _radius = result` 后临时加 `print(center_x)`，标定后移除以免影响帧率。
2. 将球沿水管移动已知距离。把像素位移的绝对值写入 `AXIS_PIXELS_PER_REFERENCE`，实际距离用毫米写入 `AXIS_POSITIVE_REFERENCE`。默认换算为 `(横坐标 − 170) × 10 / 15`。分别复核两端，若方向反了，检查安装朝向和图像镜像，避免两端同时反号。
3. 球移动时容易丢失，先检查补光和拖影。默认曝光 4000 µs、增益 50、亮度 60，检测置信度阈值 0.40。检测框可用但圆心不稳定时，检查反光并调整 `CIRCLE_THRESHOLD`。中值窗口默认 3，零点进入和退出阈值分别为 1、2。

## 3. 检查串口和漏检

[发送端](serial_uart.py)每处理完一帧图像就发送一帧 **10 字节二进制数据**，频率取决于实际处理速度。

```text
AA 55 | VALID | SEQ_L SEQ_H | X_L X_H | CRC8 | 0D 0A
```

- `VALID` 取 1 表示检测到球，取 0 时 X 必须为 0。漏检时，屏幕红点最多额外保留两帧，串口立即发送无效测量。
- `SEQ` 为小端 uint16，从 0 开始，每帧加一，65535 后回到 0。X 为小端 int16。
- CRC-8 从 VALID 算到 X_H，共 5 字节。多项式 0x07，初值 0，最高位先算，无最终异或。
- 例如 `AA 55 01 00 00 0A 00 E0 0D 0A` 表示序号 0、检测有效、相机 X = +10，主控应显示 −10。下一帧漏检时发送 `AA 55 00 01 00 00 00 16 0D 0A`。

[主控显示逻辑](../firmware/app/app_display.c)可帮助定位问题。

| VISION UART 页 | 排查方法 |
| --- | --- |
| VISION WAIT | 尚未收到合法帧。若 RX BYTE 不动，检查 TX → RX 和共地。若 ERR 增长，检查波特率、帧格式和校验 |
| BALL VALID | 观察 SEQ 是否持续变化，按上表核对方向、零点和比例 |
| BALL LOST | 串口正常收到漏检帧，检查照明、模型、遮挡和圆心检测 |
| VISION TIMEOUT | 超过 150 ms 没有合法帧，检查相机程序、串口和 AGE MS。此时不能沿用显示的旧 X |

电脑上可在仓库根目录运行以下命令。Python 3.8 及以上即可，无需安装 MaixPy。

```sh
python -B vision/tests/test_protocol.py -v
```

测试用内存替代串口，运行实际的坐标估计与组帧代码，检查标定、滤波、漏检、正负数、序号回绕和 CRC。测试范围不包含相机推理、主控执行和真机通信。

## 4. 可选图传与电脑录制

发布版默认关闭图传和新建热点。图传使用独立的 640 × 480、25 FPS、3 Mbps 视频通道，画面没有本机叠加的球心和计时信息。该脚本没有配置 RTSP 身份验证，仅在受信任的隔离网络中启用。

- **使用已有局域网**。把 [main.py](main.py) 中的 `ENABLE_RTSP` 改成 `True`，保持 [hotspot_rtsp.py](hotspot_rtsp.py) 中的 `START_WIFI_HOTSPOT = False`。电脑和相机连入同一网络，用相机实际 IP。
- **由相机新建热点**。两个开关均改为 `True`。仅在相机上创建 `/root/ball_hotspot.txt`，写一行自设密码，使用 8 至 63 个可打印 ASCII 字符。新建热点名为 `BallCamera`，默认相机 IP 为 `192.168.66.1`。如果相机已经处于热点模式，程序会沿用原热点。程序退出只停止 RTSP，热点需在设备上另行关闭。

重启程序后，在 VLC 的网络串流中打开 `rtsp://相机IP:8554/live`。也可在安装了 FFmpeg 的电脑上录制，下面按新建热点的默认 IP 举例，按 `q` 停止。

```sh
ffmpeg -rtsp_transport tcp -i rtsp://192.168.66.1:8554/live -c copy ball.mkv
```

图传需要 MaixPy 的 `network`、`rtsp` 模块和额外摄像头通道。若无法建立通道或 AI 帧率明显下降，先关掉图传再排查。设备端推流和电脑录制仍需现场验证。

## 5. 原作者版本与整车适配

本仓库采用 [Jerryfish6567/26-H- 的提交 `ac1aa3e`](https://github.com/Jerryfish6567/26-H-/commit/ac1aa3eff5131d7a15ca6f9c9e445fb0ce8fe411)。原仓库可能继续更新，复现本版时请使用同一提交的代码和模型。

| 文件 | 与该版本的关系 |
| --- | --- |
| [ball_position.py](ball_position.py)、[serial_uart.py](serial_uart.py) | 与原作者文件逐字节一致。图像右侧为正，接收端只在主控取反一次 |
| [main.py](main.py) | 使用原作者的 `newbee.mud` 及识别参数。补充署名，默认关闭推流，开启时再导入图传服务 |
| [hotspot_rtsp.py](hotspot_rtsp.py) | 不内置或输出热点口令，创建新热点时从设备本地文件读取 |
| [模型文件](models/ball/README.md) | 从原仓库的 `yolo11.7z` 提取，保留 `newbee` 原文件名和内容 |

上述四份 Python 源码在本整车项目中经作者同意按 [MIT](../LICENSES/MIT.txt) 提供。模型单独说明。

## 6. 模型与复现边界

随项目提供的是参赛工程配套的单类别 `ball` YOLO11 检测模型，`.mud` 给出 RGB 输入、归一化参数和对应的 `.cvimodel` 文件名。仓库提供部署所需的成品文件。原始训练集、训练脚本、训练参数、上游权重来源及具体转换工具版本未随工程提供，无法据此复训出同一权重。模型文件中未见单独的许可声明，详见[模型使用范围](models/ball/README.md)。

可在电脑上运行 [离线检查](../docs/validation.md)，核对模型加载路径、描述文件、类别与[两份文件的校验值](models/ball/SHA256SUMS)。
