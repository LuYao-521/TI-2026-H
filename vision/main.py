"""MaixCAM Pro 的 YOLO 识别、钢珠精定位和主流程。

视觉作者 Jerryfish6567 · https://github.com/Jerryfish6567/26-H-
本仓库默认关闭图传，保留原作者的检测、标定和发送逻辑。

各模块职责：
- ball_position.py：圆心定位、数轴位置估计和球心标记。
- hotspot_rtsp.py：热点和 RTSP 服务。
- serial_uart.py：每完成一帧识别立即发送带序号和 CRC8 的测量。
"""

from maix import app, camera, display, image, nn, time

import traceback

from ball_position import (
    AxisPositionEstimator,
    CircleLocator,
    hold_last_ball_position,
    measure_ball_position,
)
from serial_uart import SEND_TO_UART, UartPositionSender


# 仅在受信任的局域网内按需开启图传。独立热点另见 hotspot_rtsp.py。
ENABLE_RTSP = False

# YOLO 模型配置
MODEL_PATH = "/root/models/ball/newbee.mud"
CONF_TH = 0.40
IOU_TH = 0.45

# 暗光环境摄像头参数。
# exposure 的单位是微秒；设置 exposure/gain 后会切换为手动曝光。
LOW_LIGHT_MODE = True
# 快速运动模式：缩短曝光以减轻钢珠拖影；现场需要提供足够照明。
LOW_LIGHT_EXPOSURE_US = 4_000
LOW_LIGHT_GAIN = 50
LOW_LIGHT_LUMA = 60
CAMERA_STABILIZE_FRAMES = 30


def configure_camera(detector):
    """创建与 YOLO 模型输入匹配的摄像头，并应用暗光参数。

    启动后先跳过若干帧，让自动曝光和自动增益得到稳定基准；暗光模式开启时
    再切换到指定的手动曝光、增益和亮度。返回值由主流程负责关闭。
    """
    ai_cam = camera.Camera(
        detector.input_width(),
        detector.input_height(),
        detector.input_format(),
    )
    ai_cam.skip_frames(CAMERA_STABILIZE_FRAMES)
    print(f"[INFO] 自动曝光基准: {ai_cam.exposure()} us")
    print(f"[INFO] 自动增益基准: {ai_cam.gain()}")

    if LOW_LIGHT_MODE:
        ai_cam.exposure(LOW_LIGHT_EXPOSURE_US)
        ai_cam.gain(LOW_LIGHT_GAIN)
        ai_cam.luma(LOW_LIGHT_LUMA)
        ai_cam.skip_frames(5)
        print(f"[INFO] 暗光曝光已设置: {ai_cam.exposure()} us")
        print(f"[INFO] 暗光增益已设置: {ai_cam.gain()}")
        print(f"[INFO] 画面亮度已设置: {ai_cam.luma()}")
    return ai_cam


def draw_runtime_status(img, elapsed_ms, fps_value):
    """在本机屏幕左上角绘制运行时间和 AI 实际处理帧率。

    使用红色文字显示时间和帧率，不改变 RTSP 独立通道中的画面。
    """
    seconds = elapsed_ms // 1000
    status = (
        f"{seconds // 60:02d}:{seconds % 60:02d}  "
        f"AI {fps_value:.1f} FPS"
    )
    img.draw_string(4, 4, status, color=image.COLOR_RED)


def run_detection():
    """初始化全部服务并持续执行检测、测量、发送和本机显示。

    每帧先进行 YOLO 检测，再依次尝试在检测框中定位圆心；第一个成功结果
    会更新 UART 最新位置。finally 块负责关闭串口、RTSP 服务和摄像头。
    """
    detector = None
    ai_cam = None
    disp = None
    circle_locator = None
    axis_estimator = None
    uart_sender = None
    stream_service = None

    start_ms = time.ticks_ms()
    fps_value = 0.0
    fps_window_start = start_ms
    fps_window_frames = 0

    try:
        detector = nn.YOLO11(model=MODEL_PATH, dual_buff=True)
        circle_locator = CircleLocator()
        axis_estimator = AxisPositionEstimator()
        uart_sender = UartPositionSender()
        ai_cam = configure_camera(detector)
        disp = display.Display()
        if ENABLE_RTSP:
            from hotspot_rtsp import HotspotRtspService
            stream_service = HotspotRtspService()
            stream_service.start(ai_cam)

        while not app.need_exit():
            img = ai_cam.read()
            if img is None:
                continue

            objects = detector.detect(
                img,
                conf_th=CONF_TH,
                iou_th=IOU_TH,
            )
            elapsed_ms = time.ticks_ms() - start_ms
            fps_window_frames += 1

            position_int = None
            for obj in objects:
                position_int = measure_ball_position(
                    img,
                    [obj.x, obj.y, obj.w, obj.h],
                    circle_locator,
                    axis_estimator,
                )
                if position_int is not None:
                    break

            # 串口只发送当前帧真实测得的位置，不发送防闪烁所保持的历史位置。
            uart_position_int = position_int

            # 单帧霍夫圆失败时短暂沿用上一结果，仅避免画面红点闪烁。
            # 连续失败超过 MAX_LOST_FRAMES 后会自动停止保持。
            if position_int is None:
                position_int = hold_last_ball_position(
                    img,
                    circle_locator,
                    axis_estimator,
                )

            if SEND_TO_UART:
                uart_sender.send_measurement(uart_position_int)

            now_ms = time.ticks_ms()
            fps_elapsed = now_ms - fps_window_start
            if fps_elapsed >= 1000:
                fps_value = fps_window_frames * 1000.0 / fps_elapsed
                fps_window_frames = 0
                fps_window_start = now_ms

            draw_runtime_status(img, elapsed_ms, fps_value)
            disp.show(img)

    finally:
        if uart_sender is not None:
            try:
                uart_sender.close()
            except Exception as exc:
                print(f"[WARN] 关闭球心串口失败: {exc}")

        if stream_service is not None:
            stream_service.stop()

        if ai_cam is not None:
            try:
                ai_cam.close()
            except Exception:
                pass


def main():
    """程序入口：启动检测主循环。"""
    run_detection()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print("[FATAL]", exc)
        traceback.print_exc()
