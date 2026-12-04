"""Bounded ASCII command framing, independent of the CanMV UART driver."""


class CommandLines:
    def __init__(self, limit=96):
        self.limit = limit
        self.buffer = bytearray()
        self.discard = False
        self.rejected = 0

    def feed(self, data):
        lines = []
        for byte in data:
            if byte == 10:
                if not self.discard and self.buffer:
                    lines.append(bytes(self.buffer).decode())
                self.buffer = bytearray()
                self.discard = False
            elif not self.discard:
                if byte == 13:
                    continue
                if not 32 <= byte <= 126 or len(self.buffer) >= self.limit:
                    self.buffer = bytearray()
                    self.discard = True
                    self.rejected += 1
                else:
                    self.buffer.append(byte)
        return lines
