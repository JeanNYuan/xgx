"""K230 block/ring camera hardware adapter.

Deploy this entire directory as /sdcard/apps/block_detect/. The root boot file
continues to call apps.block_detect.main.main(). No motors are controlled here.
"""

import math
import os
import time
from machine import UART, FPIOA
from media.sensor import Sensor, CAM_CHN_ID_0
from media.display import Display
from media.media import MediaManager

try:
    from . import vision_config as C
    from .vision_logic import VisionSession
    from .vision_log import VisionLog
    from .vision_detection import detect_blocks, detect_rings
    from .vision_transport import CommandLines
except ImportError:
    import vision_config as C
    from vision_logic import VisionSession
    from vision_log import VisionLog
    from vision_detection import detect_blocks, detect_rings
    from vision_transport import CommandLines


def close_hardware(sensor, display_started=True, media_started=True):
    """Release all acquired resources even if one teardown call fails."""
    try:
        if sensor is not None:
            sensor.stop()
    finally:
        try:
            if display_started:
                Display.deinit()
        finally:
            if media_started:
                MediaManager.deinit()


def create_hardware():
    sensor = None
    display_started = media_started = False
    try:
        pins = FPIOA()
        pins.set_function(C.UART_TX_PIN, FPIOA.UART1_TXD)
        pins.set_function(C.UART_RX_PIN, FPIOA.UART1_RXD)
        uart = UART(C.UART_ID, C.UART_BAUD)
        sensor = Sensor(width=C.WIDTH, height=C.HEIGHT)
        sensor.reset()
        sensor.set_framesize(width=C.WIDTH, height=C.HEIGHT, chn=CAM_CHN_ID_0)
        sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
        # These optional calibration APIs are absent on some CanMV firmwares.
        for name, args in (
            ("set_auto_exposure", {"exposure_us": 20000}),
            ("set_auto_gain", {"gain_db": 8}),
            ("set_auto_wb", {"rgb_gain_db": (60, 60, 60)}),
        ):
            method = getattr(sensor, name, None)
            if method is not None:
                try:
                    method(False, **args)
                except Exception:
                    pass
        if C.DISPLAY_ENABLED:
            display_started = True
            Display.init(Display.ST7701, width=640, height=480, to_ide=True)
        media_started = True
        MediaManager.init()
        sensor.run()
        return sensor, uart
    except Exception:
        # main() has not received the sensor yet, so this scope owns cleanup.
        close_hardware(sensor, display_started, media_started)
        raise


def draw_sample(img, detections, sample, session):
    for color, cx, cy, rect in detections:
        img.draw_rectangle(rect, color=(0, 255, 0), thickness=1)
    if sample.rect is not None:
        img.draw_rectangle(sample.rect, color=(255, 255, 0), thickness=3)
        img.draw_string(
            sample.rect[0],
            max(sample.rect[1] - 14, 0),
            "TX " + sample.color,
            color=(255, 255, 0),
            scale=1.5,
        )
    img.draw_cross(C.CENTER_X, C.CENTER_Y, color=(255, 0, 0), size=12, thickness=2)
    img.draw_string(
        4,
        4,
        "%s phase:%d TX:%s st:%d" % (session.mode, session.phase, sample.color, sample.state),
        color=(255, 255, 255),
        scale=1.5,
    )
    img.draw_string(
        4,
        24,
        "dx:%d dy:%d aligned:%d" % (sample.dx, sample.dy, int(sample.aligned)),
        color=(255, 255, 0),
        scale=1.5,
    )
    Display.show_image(img)


def main():
    sensor = None
    log = VisionLog(C.LOG_PATH)
    session = VisionSession()
    commands = CommandLines()
    last_send = last_print = 0
    os.exitpoint(os.EXITPOINT_ENABLE)
    try:
        sensor, uart = create_hardware()
        log.event("READY", "sensor running; UART1 115200; sample interval 250ms")
        log.flush(force=True)
        while True:
            os.exitpoint()
            now = time.ticks_ms()
            try:
                data = uart.read()
            except Exception as error:
                log.event("RX_ERROR", repr(error))
                data = None
            if data:
                for line in commands.feed(data):
                    accepted = session.command(line, now)
                    log.event(
                        "RX",
                        "command=%r accepted=%r sid=%d phase=%d mode=%s"
                        % (line, accepted, session.session, session.phase, session.mode),
                    )
            try:
                frame = sensor.snapshot(chn=CAM_CHN_ID_0)
                if frame is None:
                    log.event("CAMERA_EMPTY", "snapshot returned None")
                    log.flush()
                    time.sleep_ms(5)
                    continue
                # Overlays need an owned image; detection-only mode avoids the copy.
                img = frame.copy() if C.DISPLAY_ENABLED else frame
            except Exception as error:
                log.event("CAMERA_ERROR", repr(error))
                log.flush()
                time.sleep_ms(5)
                continue  # no synthetic sample: F407 detects a real stream timeout
            detections = (
                detect_rings(img, session.target) if session.mode == "ring" else detect_blocks(img)
            )
            sample = session.update(detections, now)
            sent = None
            if time.ticks_diff(now, last_send) >= C.SEND_INTERVAL_MS:
                packet = session.encode(sample)
                try:
                    written = uart.write(packet)
                    sent = packet
                    if written != len(packet):
                        log.event("TX_SHORT", "written=%r packet=%r" % (written, packet))
                except Exception as error:
                    log.event("TX_ERROR", repr(error))
                last_send = now
            log.sample(session, detections, sample, sent)
            if C.DISPLAY_ENABLED:
                draw_sample(img, detections, sample, session)
            if C.PRINT_INTERVAL_MS and time.ticks_diff(now, last_print) >= C.PRINT_INTERVAL_MS:
                print(session.encode(sample).decode().strip())
                last_print = now
    except Exception as error:
        log.event("CRASH", repr(error))
        raise
    finally:
        log.event("EXIT", "perception stopped")
        log.flush(force=True)
        if sensor is not None:
            close_hardware(sensor, C.DISPLAY_ENABLED)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
