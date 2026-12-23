"""UART 实时发送模块。"""

from maix import err, pinmap, uart

import struct


SEND_TO_UART = True
UART_DEVICE = "/dev/ttyS1"
UART_BAUDRATE = 115200
UART_TX_PIN = "A19"
UART_RX_PIN = "A18"

# 10 字节串口帧：
# AA 55 | VALID | SEQ_L SEQ_H | X_L X_H | CRC8 | 0D 0A
# SEQ 为 uint16 小端序，X 为有符号 int16 小端序。
# CRC8 使用多项式 0x07、初值 0x00，校验 VALID 到 X_H。
UART_FRAME_HEAD_0 = 0xAA
UART_FRAME_HEAD_1 = 0x55
UART_FRAME_TAIL_0 = 0x0D
UART_FRAME_TAIL_1 = 0x0A
UART_CRC8_POLYNOMIAL = 0x07
INT16_MIN = -32768
INT16_MAX = 32767


class UartPositionSender:
    """每完成一帧 AI 图像处理，立即向 UART1 发送该帧的位置。"""

    def __init__(self, device=UART_DEVICE, baudrate=UART_BAUDRATE):
        self.serial = None
        self.sequence = 0

        if not SEND_TO_UART:
            return

        err.check_raise(
            pinmap.set_pin_function(UART_TX_PIN, "UART1_TX"),
            "Failed to map UART1 TX pin",
        )
        err.check_raise(
            pinmap.set_pin_function(UART_RX_PIN, "UART1_RX"),
            "Failed to map UART1 RX pin",
        )
        self.serial = uart.UART(device, baudrate)
        print("[INFO] Ball-center UART ready:", device, baudrate)
        print(
            "[INFO] UART sends once per AI frame: "
            "VALID=1 when detected, VALID=0 when missing, CRC8 enabled"
        )

    @staticmethod
    def _clamp_int16(value):
        """把位置限制到串口协议规定的有符号 int16 范围。"""
        return max(INT16_MIN, min(INT16_MAX, int(value)))

    @staticmethod
    def _crc8(data):
        """计算协议使用的 CRC-8/ATM 校验值。

        参数 data 只包含 VALID、SEQ 和 X，不包含帧头、CRC自身与帧尾。
        """
        crc = 0
        for value in data:
            crc ^= value
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ UART_CRC8_POLYNOMIAL) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc

    def send_measurement(self, position_int):
        """为当前识别帧组包并立即发送一次测量。

        position_int=None 表示本帧未检测到小球，此时发送 VALID=0、X=0。
        序号对每幅已经处理的图像递增，使 TI 能识别丢帧、重复帧和数据新鲜度。
        """
        valid = position_int is not None
        position_int = (
            self._clamp_int16(position_int)
            if valid
            else 0
        )
        sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0xFFFF

        if self.serial is None:
            return False

        payload = struct.pack(
            "<BHh",
            0x01 if valid else 0x00,
            sequence,
            position_int,
        )
        crc = self._crc8(payload)
        frame = struct.pack(
            "<BB",
            UART_FRAME_HEAD_0,
            UART_FRAME_HEAD_1,
        ) + payload + struct.pack(
            "<BBB",
            crc,
            UART_FRAME_TAIL_0,
            UART_FRAME_TAIL_1,
        )
        sent = self.serial.write(frame)
        if sent != len(frame):
            print(
                "[WARN] UART send incomplete:",
                sent,
                "/",
                len(frame),
            )
            return False
        return True

    def close(self):
        """关闭串口设备。"""
        if self.serial is not None:
            self.serial.close()
            self.serial = None
