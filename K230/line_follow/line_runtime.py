"""UART/pipeline adapter; the launcher keeps owning the camera lifecycle."""

import os
import struct
import time

try:
    from . import line_config as C
    from .line_logic import LineTracker, get_img_info
    from .line_protocol import Proto
    from .ring_telemetry import RingTelemetry
except ImportError:
    import line_config as C
    from line_logic import LineTracker, get_img_info
    from line_protocol import Proto
    from ring_telemetry import RingTelemetry


class CommandReceiver:
    """Bound text memory and discard oversized lines through their terminator.

    Binary traffic is parsed separately by Proto. Only printable ASCII can
    enter a text command; a binary prefix cannot manufacture a RUN command.
    """

    def __init__(self):
        self.text = bytearray()
        self.discard = False

    def feed(self, data):
        commands = []
        for byte in data:
            if byte == 10:
                if not self.discard and self.text:
                    commands.append(bytes(self.text).decode().strip())
                self.text = bytearray()
                self.discard = False
            elif not self.discard:
                if byte == 13:
                    continue
                if not 32 <= byte <= 126 or len(self.text) >= 96:
                    self.text = bytearray()
                    self.discard = True
                else:
                    self.text.append(byte)
        return commands


class CsvLog:
    def __init__(self):
        self.initialized = False
        self.last_ms = 0

    def write(self, now, state, error, flags, threshold):
        if not C.DEBUG_LOG_ENABLE or time.ticks_diff(now, self.last_ms) < C.DEBUG_LOG_INTERVAL:
            return
        self.last_ms = now
        try:
            with open(C.DEBUG_LOG_PATH, "a" if self.initialized else "w") as stream:
                if not self.initialized:
                    stream.write("t_ms,line_x,error_px,flags,threshold\n")
                x = -1 if state["line_x"] is None else state["line_x"]
                stream.write("%d,%d,%d,%d,%d\n" % (now, x, error, flags, threshold))
            self.initialized = True
        except Exception:
            pass  # SD diagnostics never own the perception loop.


def run_refcar(pl, uart, proto=None, should_exit=None):
    """Stream pixel error after RUN; text STOP keeps perception running.

    Binary CTRL 1/2 pauses/resumes error telemetry, as in the original firmware.
    Repeated RUN never resets the tracker or ring-event identity.
    """
    proto = Proto() if proto is None else proto
    tracker = LineTracker()
    rings = RingTelemetry()
    commands = CommandReceiver()
    log = CsvLog()
    running = paused = False
    geometry = None
    last_send = time.ticks_ms()
    while True:
        os.exitpoint()
        try:
            data = uart.read()
        except Exception:
            data = None
        if data:
            for command in commands.feed(data):
                if command == "$RUN" or command.startswith("$RUN,"):
                    try:
                        fields = command.split(",")
                        sid = int(fields[1]) if len(fields) > 1 else 0
                    except ValueError:
                        continue
                    if not 0 <= sid <= 0xFFFFFFFF:
                        continue
                    if sid != rings.session:
                        rings.reset(sid)
                    running = True
            for command, payload in proto.feed(data):
                if command == 32 and payload:
                    if payload[0] in (1, 2):
                        paused = payload[0] == 1
                elif command == 63:
                    stamp = struct.unpack("<H", payload[:2])[0] if len(payload) >= 2 else 0
                    uart.write(proto.pong(stamp, 1))
        if not running:
            time.sleep_ms(5)
            continue
        if not C.HEADLESS and should_exit is not None and should_exit():
            return
        img = pl.get_frame()
        if img is None:
            # Never publish old geometry as a fresh camera frame.
            time.sleep_ms(5)
            continue
        if geometry is None:
            geometry = get_img_info(img)
        width, height, layout = geometry
        state = tracker.update(img, width, height, layout)
        error = state["error"]
        error = 0 if error is None else max(-C.ERROR_PX_MAX, min(C.ERROR_PX_MAX, int(error)))
        flags = 2 if state["place"] else 0
        now = time.ticks_ms()
        if rings.session:
            rings.update_ring_detector(
                rings.detect_ring_color(img, width, height, layout), now, uart
            )
        log.write(now, state, error, flags, tracker.threshold)
        pl.show_image()
        if not paused and time.ticks_diff(now, last_send) >= C.UART_SEND_INTERVAL_MS:
            try:
                uart.write(proto.error(error, flags))
            except Exception:
                pass
            last_send = now
