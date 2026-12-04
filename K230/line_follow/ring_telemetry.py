"""Optional mission ring events; independent of line steering perception."""

import time

try:
    from .line_config import *
except ImportError:
    from line_config import *


class RingTelemetry:
    def __init__(self):
        self.reset(0)

    def reset(self, session):
        self.session = session
        self.ring_event_id = 0
        self.ring_candidate = None
        self.ring_candidate_ms = 0
        self.ring_latched = False
        self.ring_latched_color = None
        self.ring_last_tx_ms = 0
        self.ring_last_seen_ms = 0

    def ring_color_at(self, r, g, b):
        """Classify a bright RGB sample; reject low-chroma background pixels."""
        mx = max(r, g, b)
        if mx < 90:
            return None
        mn = min(r, g, b)
        if mx - mn < RING_CHROMA:
            return None
        if r == mx and r - g >= RING_CHROMA and (r - b >= RING_CHROMA):
            return "R"
        if g == mx and g - r >= RING_CHROMA and (g - b >= RING_CHROMA):
            return "G"
        if b == mx and b - r >= RING_CHROMA and (b - g >= RING_CHROMA):
            return "B"
        return None

    def detect_ring_color(self, img, cam_w, cam_h, layout):
        """Choose the dominant calibrated ring color in the scaled ROI."""
        sx = cam_w / BASE_WIDTH
        sy = cam_h / BASE_HEIGHT
        rx, ry, rw, rh = RING_ROI_BASE
        x0 = max(0, min(cam_w - 1, int(rx * sx)))
        y0 = max(0, min(cam_h - 1, int(ry * sy)))
        x1 = max(x0 + 1, min(cam_w, int((rx + rw) * sx)))
        y1 = max(y0 + 1, min(cam_h, int((ry + rh) * sy)))
        counts = {"R": 0, "G": 0, "B": 0}
        step = RING_SCAN_STEP
        if layout == 0:
            for yy in range(y0, y1, step):
                for xx in range(x0, x1, step):
                    c = self.ring_color_at(img[0, yy, xx], img[1, yy, xx], img[2, yy, xx])
                    if c is not None:
                        counts[c] += 1
        else:
            for yy in range(y0, y1, step):
                for xx in range(x0, x1, step):
                    c = self.ring_color_at(img[yy, xx, 0], img[yy, xx, 1], img[yy, xx, 2])
                    if c is not None:
                        counts[c] += 1
        best = max(counts, key=lambda k: counts[k])
        return best if counts[best] >= RING_MIN_PX else None

    def send_ring(self, event_id, color, uart):
        """$RING,<session>,<event_id>,<color>\\n"""
        if not self.session:
            return
        try:
            uart.write(("$RING,%d,%d,%s\n" % (self.session, event_id & 65535, color)).encode())
        except Exception:
            pass

    def update_ring_detector(self, detected, now_ms, uart):
        """Debounce for 200 ms, resend each 100 ms, rearm after 500 ms lost."""
        if detected is None:
            if (
                self.ring_last_seen_ms
                and time.ticks_diff(now_ms, self.ring_last_seen_ms) >= RING_REARM_MS
            ):
                self.ring_latched = False
                self.ring_latched_color = None
                self.ring_candidate = None
            return False
        self.ring_last_seen_ms = now_ms
        if self.ring_latched and detected == self.ring_latched_color:
            if time.ticks_diff(now_ms, self.ring_last_tx_ms) >= RING_RESEND_MS:
                self.send_ring(self.ring_event_id, self.ring_latched_color, uart)
                self.ring_last_tx_ms = now_ms
            return False
        if self.ring_candidate != detected:
            self.ring_candidate = detected
            self.ring_candidate_ms = now_ms
            self.ring_latched = False
            return False
        if time.ticks_diff(now_ms, self.ring_candidate_ms) < RING_STABLE_MS:
            return False
        if self.ring_latched:
            return False
        self.ring_event_id = self.ring_event_id + 1 & 65535
        self.ring_latched = True
        self.ring_latched_color = detected
        self.ring_last_tx_ms = now_ms
        self.send_ring(self.ring_event_id, detected, uart)
        print(">>>  #%d =%s" % (self.ring_event_id, detected))
        return True
