"""在仓库根目录运行 python -B tools/tests/check_vision_link.py，需 C99 编译器。"""

import io
import os
from contextlib import redirect_stdout
from pathlib import Path
import runpy
import shutil
import subprocess
import sys
import tempfile
from unittest.mock import Mock, patch


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def wire_data():
    # 仅替换 MaixPy 硬件接口，实际发送器负责序号、编码和 CRC。
    port = io.BytesIO()
    maix = Mock()
    maix.uart.UART.return_value = port
    with patch.dict(sys.modules, {"maix": maix}):
        module = runpy.run_path(str(ROOT / "vision/serial_uart.py"))
        with redirect_stdout(io.StringIO()):  # 忽略真实设备初始化提示
            sender = module["UartPositionSender"]()

    sender.sequence = 65535
    frames = []
    for x in (10, -50, None, 20, 0, 5, 12, 50):
        start = port.tell()
        if not sender.send_measurement(x):
            raise RuntimeError("视觉端发送失败")
        frames.append(bytearray(port.getvalue()[start:]))
    frames[5][5] ^= 1     # 数据位翻转，原 CRC 保持不变
    frames[6][-1] ^= 1    # 帧尾损坏
    # 丢弃序号 2，重发最后一帧。十六进制文本传输避免 Windows 转换 CRLF。
    stream = frames[:3] + frames[4:] + frames[-1:]
    return " ".join(frame.hex(" ") for frame in stream)


def main():
    compilers = map(shutil.which, ("cc", "gcc", "clang", "zig"))
    cc = os.environ.get("CC") or next(filter(None, compilers), None)
    if not cc:
        raise SystemExit("未找到 C 编译器，请将 CC 设置为 gcc、clang 或 zig 的可执行文件路径")
    compiler = [cc, "cc"] if Path(cc).stem.lower() == "zig" else [cc]
    middleware = ROOT / "firmware/middleware"
    build = Path(tempfile.mkdtemp(prefix="car26-vision-"))
    exe = build / ("receiver.exe" if os.name == "nt" else "receiver")
    print("Host build:", build, flush=True)
    subprocess.run([
        *compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-I", str(middleware), str(middleware / "vision_protocol.c"),
        str(HERE / "vision_receiver.c"), "-o", str(exe),
    ], cwd=build, check=True)
    subprocess.run([str(exe)], input=wire_data(), text=True, check=True)


if __name__ == "__main__":
    main()
