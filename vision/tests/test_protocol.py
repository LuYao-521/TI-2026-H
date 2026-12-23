"""在普通电脑上验证视觉端的坐标换算与 UART 帧，无需 MaixPy 或串口。"""

import io
import runpy
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch


VISION = Path(__file__).resolve().parents[1]


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        # 只替换 MaixPy 的硬件接口，实际组帧、CRC 和坐标算法均来自部署文件。
        self.port = io.BytesIO()
        maix = Mock()
        maix.uart.UART.return_value = self.port
        with patch.dict(sys.modules, {"maix": maix}):
            sender = runpy.run_path(str(VISION / "serial_uart.py"))
            axis = runpy.run_path(str(VISION / "ball_position.py"))
        with redirect_stdout(io.StringIO()):
            self.sender = sender["UartPositionSender"]()
        self.estimator = axis["AxisPositionEstimator"]

    def test_axis(self):
        for pixel_x, position in [(95, -50), (170, 0), (185, 10), (245, 50)]:
            with self.subTest(pixel_x=pixel_x):
                self.assertEqual(self.estimator().update(pixel_x), position)

    def test_median_and_zero_hysteresis(self):
        axis = self.estimator()
        positions = [axis.update(x) for x in (170, 185, 170, 185, 170, 170)]
        self.assertEqual(positions, [0, 5, 0, 10, 0, 0])
        axis = self.estimator()
        self.assertEqual(axis.update(172), 0)  # 尚未达到离开零点的阈值
        self.assertEqual(axis.update(175), 2)

    def test_uart_frames(self):
        self.sender.sequence = 65535
        # 负数、序号回绕、漏检和确实在零点的帧。
        for position, frame in [
            (-50, "AA 55 01 FF FF CE FF 50 0D 0A"),
            (10, "AA 55 01 00 00 0A 00 E0 0D 0A"),
            (None, "AA 55 00 01 00 00 00 16 0D 0A"),
            (0, "AA 55 01 02 00 00 00 4E 0D 0A"),
        ]:
            with self.subTest(position=position):
                start = self.port.tell()
                self.assertTrue(self.sender.send_measurement(position))
                self.assertEqual(self.port.getvalue()[start:], bytes.fromhex(frame))


if __name__ == "__main__":
    unittest.main()
