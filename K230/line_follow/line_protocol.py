"""Wire encoding without camera or UI dependencies."""

import struct

try:
    from .line_config import ERROR_PX_MAX
except ImportError:
    from line_config import ERROR_PX_MAX


def crc8(data):
    """CRC8: poly=0x07 init=0x00  LEN~PAYLOAD"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 128:
                crc = (crc << 1 ^ 7) & 255
            else:
                crc = crc << 1 & 255
    return crc


class Proto(object):
    """Bounded AA55 binary command decoder and telemetry encoder."""

    def __init__(self):
        self.seq = 0
        self.rx_state = 0
        self.rx_len = 0
        self.rx_buf = bytearray()

    def _frame(self, cmd, payload=b""):
        self.seq = self.seq + 1 & 255
        body = bytes([len(payload), cmd, self.seq]) + payload
        return b"\xaaU" + body + bytes([crc8(body)])

    def error(self, error_px, flags):
        """0x22: signed pixel error and flags; bit 1 means lost line."""
        v = min(ERROR_PX_MAX, max(-ERROR_PX_MAX, int(error_px)))
        return self._frame(34, struct.pack("<hB", v, flags & 255))

    def pong(self, ts, state):
        """0x2F PONG: ts u16, state u8"""
        return self._frame(47, struct.pack("<HB", ts & 65535, state & 255))

    def feed(self, data):
        out = []
        for b in data:
            if self.rx_state == 0:
                if b == 170:
                    self.rx_state = 1
            elif self.rx_state == 1:
                if b == 85:
                    self.rx_state = 2
                elif b != 170:
                    self.rx_state = 0
            elif self.rx_state == 2:
                if b > 32:
                    self.rx_state = 0
                else:
                    self.rx_len = b
                    self.rx_buf = bytearray()
                    self.rx_state = 3
            elif self.rx_state == 3:
                self.rx_buf.append(b)
                if len(self.rx_buf) >= self.rx_len + 3:
                    self.rx_state = 0
                    cmd = self.rx_buf[0]
                    seq = self.rx_buf[1]
                    payload = bytes(self.rx_buf[2 : 2 + self.rx_len])
                    crc = self.rx_buf[2 + self.rx_len]
                    if crc == crc8(bytes([self.rx_len, cmd, seq]) + payload):
                        out.append((cmd, payload))
        return out
