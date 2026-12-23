"""MaixCAM 热点与 RTSP 推流模块。"""

from maix import err, image, network, rtsp


# 热点配置
AP_SSID = "BallCamera"
AP_PASSWORD_FILE = "/root/ball_hotspot.txt"
AP_IP = "192.168.66.1"
AP_NETMASK = "255.255.255.0"
AP_MODE = "g"
AP_CHANNEL = 6

# 仅在 main.py 开启图传时生效。默认使用设备当前网络。
START_WIFI_HOTSPOT = False

# RTSP 配置
STREAM_WIDTH = 640
STREAM_HEIGHT = 480
STREAM_FPS = 25
STREAM_BITRATE = 3_000_000
RTSP_PORT = 8554


def start_wifi_hotspot():
    """启动或复用 MaixCAM Pro 的 Wi-Fi AP 热点。

    如果设备已经处于 AP 模式则不重复启动；否则使用本模块顶部的网络参数
    创建热点。返回 Wifi 对象，调用方必须保留引用以避免运行期间被回收。
    """
    wifi = network.wifi.Wifi()

    if wifi.is_ap_mode():
        print("[INFO] MaixCAM 当前已经处于 Wi-Fi AP 模式")
    else:
        # 密码仅保存在设备上。未配置时拒绝开启新热点。
        with open(AP_PASSWORD_FILE, "r", encoding="utf-8") as f:
            password = f.read().strip()
        if not 8 <= len(password) <= 63 or not all(
            32 <= ord(ch) <= 126 for ch in password
        ):
            raise ValueError("热点密码需为 8 至 63 个可打印 ASCII 字符")
        print(f"[INFO] 正在启动 Wi-Fi 热点: {AP_SSID}")
        result = wifi.start_ap(
            ssid=AP_SSID,
            password=password,
            mode=AP_MODE,
            channel=AP_CHANNEL,
            ip=AP_IP,
            netmask=AP_NETMASK,
            hidden=False,
        )
        err.check_raise(result, "启动 Wi-Fi 热点失败")
        print(f"[INFO] 热点名称: {AP_SSID}，MaixCAM IP: {AP_IP}")
    return wifi


class HotspotRtspService:
    """统一管理热点对象、RTSP 摄像头通道和 RTSP 服务。"""

    def __init__(self, start_hotspot=START_WIFI_HOTSPOT):
        """创建尚未启动的服务管理器。

        start_hotspot=False 时只启动 RTSP，并沿用设备当前网络；设为 True
        时会先创建热点，再建立视频通道和 RTSP 服务。
        """
        self.start_hotspot = start_hotspot
        self.wifi_ap = None
        self.stream_cam = None
        self.server = None

    def start(self, ai_cam):
        """从 AI 摄像头增加独立 NV21 通道并启动 RTSP 推流。

        参数 ai_cam 是主流程已经初始化的摄像头。该方法会保存热点、视频
        通道和 RTSP 对象，后续必须调用 stop() 释放服务资源。
        """
        if self.start_hotspot:
            self.wifi_ap = start_wifi_hotspot()

        # RTSP 要求使用 NV21（YVU420SP）格式。
        self.stream_cam = ai_cam.add_channel(
            STREAM_WIDTH,
            STREAM_HEIGHT,
            image.Format.FMT_YVU420SP,
            fps=STREAM_FPS,
            buff_num=4,
        )
        self.server = rtsp.Rtsp(
            port=RTSP_PORT,
            fps=STREAM_FPS,
            bitrate=STREAM_BITRATE,
        )

        bind_result = self.server.bind_camera(self.stream_cam)
        err.check_raise(bind_result, "RTSP 绑定摄像头失败")

        start_result = self.server.start()
        err.check_raise(start_result, "RTSP 服务启动失败")

        print(f"[INFO] RTSP 推流已启动: rtsp://<设备当前IP>:{RTSP_PORT}/live")
        print(
            f"[INFO] 视频参数: {STREAM_WIDTH}x{STREAM_HEIGHT} "
            f"{STREAM_FPS} FPS {STREAM_BITRATE} bps"
        )

    def stop(self):
        """停止 RTSP 并释放本模块保存的资源引用。

        为保持原程序行为，这里不会主动关闭 Wi-Fi 热点，因此程序退出后
        已连接设备仍可保持网络连接。
        """
        if self.server is not None:
            try:
                self.server.stop()
                print("[INFO] RTSP 推流已停止")
            except Exception as exc:
                print(f"[WARN] 停止 RTSP 失败: {exc}")
            self.server = None

        # stream_cam 绑定后由 RTSP 管理，停止服务后释放引用。
        self.stream_cam = None

        # 不主动 stop_ap，方便程序退出后电脑仍能连接设备。
        self.wifi_ap = None
