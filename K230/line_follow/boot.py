"""Optional headless SD-card entry, derived from the uploaded boot script.

Keeps the same channel formats and capture size, without LVGL/TOUCH/Display
imports or the unused OSD image. Existing app.Proto/run_refcar imports also work.
"""

import os
import sys
import time
import nncase_runtime as nn
from media.sensor import (
    Sensor,
    CAM_CHN_ID_1,
    CAM_CHN_ID_2,
    PIXEL_FORMAT_YUV_SEMIPLANAR_420,
    PIXEL_FORMAT_RGB_565,
    PIXEL_FORMAT_RGB_888_PLANAR,
)
from media.media import MediaManager
from ybUtils.YbUart import YbUart
from ybUtils.Configuration import Configuration

try:
    from .line_protocol import Proto
    from .line_runtime import run_refcar
except ImportError:
    from line_protocol import Proto
    from line_runtime import run_refcar


class HeadlessPipeLine:
    """Minimal PipeLine replacement: camera capture only, no Display at all."""

    def __init__(self, rgb_size=(640, 480)):
        # 640 已是 16 的整数倍，直接取整对齐
        w = (rgb_size[0] + 15) // 16 * 16
        self.rgb888p_size = [w, rgb_size[1]]
        self.display_size = [640, 480]
        self.sensor = None
        self.osd_img = None
        self.media_started = False

    def create(self, ch1_frame_size=None):
        nn.shrink_memory_pool()
        self.sensor = Sensor(fps=30)
        self.sensor.reset()
        # Channel 0: preview (configured but NOT bound to any display)
        self.sensor.set_framesize(w=self.display_size[0], h=self.display_size[1])
        self.sensor.set_pixformat(PIXEL_FORMAT_YUV_SEMIPLANAR_420)
        # Channel 1: reserved
        if ch1_frame_size is not None:
            self.sensor.set_framesize(w=ch1_frame_size[0], h=ch1_frame_size[1], chn=CAM_CHN_ID_1)
        else:
            self.sensor.set_framesize(
                w=self.display_size[0], h=self.display_size[1], chn=CAM_CHN_ID_1
            )
        self.sensor.set_pixformat(PIXEL_FORMAT_RGB_565, chn=CAM_CHN_ID_1)
        # Channel 2: AI input (RGB888 planar) -- get_frame() reads this
        self.sensor.set_framesize(w=self.rgb888p_size[0], h=self.rgb888p_size[1], chn=CAM_CHN_ID_2)
        self.sensor.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)
        # The headless runtime never draws an OSD image. Avoid allocating an
        # unused 640x480 ARGB8888 buffer (1,228,800 raw pixel bytes).
        self.media_started = True
        MediaManager.init()
        self.sensor.run()

    def get_frame(self):
        frame = self.sensor.snapshot(chn=CAM_CHN_ID_2)
        return frame.to_numpy_ref()

    def destroy(self):
        sensor, self.sensor = self.sensor, None
        try:
            if sensor is not None:
                sensor.stop()
        finally:
            if self.media_started:
                self.media_started = False
                MediaManager.deinit()

    def get_display_size(self):
        return self.display_size

    def show_image(self):
        pass  # No display: intentionally empty


def main():
    pipeline = None
    try:
        try:
            from ybUtils.YbKey import YbKey

            key = YbKey()
            if key.is_pressed():
                time.sleep_ms(10)
                if key.is_pressed():
                    print("KEY held: abort headless line follow")
                    return
        except Exception:
            pass
        config = Configuration.load_from_file("/sdcard/configs/sys_config.json")
        sensor_config = config.get_section("sensor")
        channel_size = [sensor_config.get("ch1_width", 640), sensor_config.get("ch1_height", 480)]
        pipeline = HeadlessPipeLine()
        pipeline.create(ch1_frame_size=channel_size)
        run_refcar(pipeline, YbUart(baudrate=115200), Proto())
    except Exception as error:
        print("HEADLESS line_follow CRASH:", repr(error))
        try:
            sys.print_exception(error, sys.stdout)
        except Exception:
            pass
        try:
            with open("/sdcard/error_log.txt", "w") as stream:
                stream.write("headless crash: %r\n" % (error,))
        except Exception:
            pass
    finally:
        if pipeline is not None:
            pipeline.destroy()


if __name__ == "__main__":
    main()
