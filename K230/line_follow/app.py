"""Existing launcher entry; numerical perception and transport live in separate modules."""

import gc
import sys
import time
import lvgl as lv
import image
from machine import TOUCH
from media.display import Display
from ybMain.base_app import BaseApp

try:
    from .line_config import HEADLESS
    from .line_protocol import Proto, crc8
    from .line_runtime import run_refcar
except ImportError:
    from line_config import HEADLESS
    from line_protocol import Proto, crc8
    from line_runtime import run_refcar

# Headless deployments do not open a touch device at import time.
tp = None
if not HEADLESS:
    try:
        tp = TOUCH(0)
    except Exception:
        pass


class App(BaseApp):

    def __init__(self, app_manager):
        try:
            with open("/sdcard/apps/line_follow/icon.png", "rb") as f:
                bg_image_cache = f.read()
                img_bg = lv.img_dsc_t({"data_size": len(bg_image_cache), "data": bg_image_cache})
        except Exception:
            img_bg = None
        self.app_manager = app_manager
        self.config = app_manager.config
        self.text_config = app_manager.text_config
        super().__init__(app_manager, name="", icon=img_bg)
        self.uart = getattr(app_manager, "uart", None)
        self.pl = app_manager.pl

    def initialize(self):
        self._on_start(None)

    def _on_start(self, evt):
        try:
            proto = Proto()
            run_refcar(self.pl, self.uart, proto, should_exit=self._should_exit)
        except Exception as e:
            log = "line_follow CRASH: %r\n" % e
            print("!!!", log)
            try:
                sys.print_exception(e, sys.stdout)
            except Exception:
                pass
            try:
                with open("/sdcard/error_log.txt", "w") as f:
                    f.write(log)
            except Exception:
                pass
            try:
                self.model_dialog.show(
                    title="",
                    content=str(e),
                    icon_symbol=lv.SYMBOL.WARNING,
                    btn_texts=[""],
                    width=480,
                    height=300,
                )
            except Exception:
                pass
        finally:
            try:
                img2 = image.Image(640, 480, image.ARGB8888)
                img2.clear()
                Display.show_image(img2, 0, 0, Display.LAYER_OSD3)
            except Exception:
                pass
            gc.collect()
            time.sleep(0.1)
            gc.collect()

    def _should_exit(self):
        if HEADLESS or tp is None:
            return False
        touches = tp.read(1)
        return bool(
            touches
            and touches[0].event == TOUCH.EVENT_DOWN
            and touches[0].x < 100
            and touches[0].y < 100
        )

    def deinitialize(self):
        gc.collect()
