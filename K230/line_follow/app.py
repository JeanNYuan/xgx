# -*- coding: utf-8 -*-
# ============================================================
#  App v9-slim
# = 20ms 
#           / 3 =
#            3 =
#           +
#  + 
#  ll-xuyan/k230-dual-line-track-car
#    =  ROI 
#    = AI kmodel //
#          deploy_config/kmodel SD 
#  = AA55  v1.0v7.1  10 
#   AA 55 | LEN | CMD | SEQ | PAYLOAD | CRC8(poly 0x07)
#    0x22 STEER   20mssteer i16(-1000~1000, = =)
#                            + flags u8(bit0= bit1=)
#    0x2F PONG    0x3F PING 
#    0x20 CTRL   1= 2= 3=
#   + V3 2026-12-02 STEER 
#   K230:  `$RUN\n`()  `$RUN,<session>\n`(V3)
#              `$STOP\n` = ( ID )
#   K230: 0x22 STEER  20ms (error_px + flags)
#               `$RING,<session>,<event_id>,<color>\n` = 
#    session / session  RUN 
#    2/4 F407 
# GUI =  v7.1  BaseApp launcher  +  + (error_log.txt)
# ============================================================
import lvgl as lv
import os, sys, gc, time, _thread, struct
from ybMain.base_app import BaseApp
from machine import TOUCH
import image
from media.sensor import *      #  OSD  show_image init launcher 
from media.display import *
from media.media import *

# / TOUCH(0)  RuntimeError 
#   HEADLESS  None
try:
    tp = TOUCH(0)
except Exception:
    tp = None

PRINT_DEBUG = False

USE_LAST_ERROR_WHEN_LOST = False   # 
MAX_LOST_KEEP_FRAMES = 0

UART_SEND_INTERVAL_MS = 20

# ---- SD ----
DEBUG_LOG_ENABLE   = True
DEBUG_LOG_PATH     = "/sdcard/line_debug.csv"
DEBUG_LOG_INTERVAL = 50      # ms50=20Hz SD  IO
_debug_log_init    = False
_debug_log_last    = 0


def debug_log(now_ms, fps, line_x, raw_error, send_error, steer, place,
              flags, thr, fit, lost, cross, fiterr, hbest, hcnt, hseen,
              straight=0, hthick=0, cd_left=0):
    """ SD  CSV"""
    global _debug_log_init, _debug_log_last
    if not DEBUG_LOG_ENABLE:
        return
    if not _debug_log_init:
        try:
            with open(DEBUG_LOG_PATH, "w") as f:
                f.write("t_ms,fps,line_x,raw_err,send_err,steer,place,flags,thr,fit,lost,cross,fiterr,hbest,hcnt,hseen,straight,hthick,cd_left\n")
            _debug_log_init = True
            _debug_log_last = -DEBUG_LOG_INTERVAL
        except Exception:
            return
    if time.ticks_diff(now_ms, _debug_log_last) < DEBUG_LOG_INTERVAL:
        return
    _debug_log_last = now_ms
    try:
        with open(DEBUG_LOG_PATH, "a") as f:
            f.write("%d,%d,%s,%s,%s,%d,%d,%d,%s,%d,%d,%d,%s,%d,%d,%d,%d,%d,%d\n" %
                    (now_ms, int(fps),
                     -1 if line_x is None else line_x,
                     -9999 if raw_error is None else raw_error,
                     -9999 if send_error is None else send_error,
                     steer, place, flags,
                     -1 if thr is None else thr,
                     1 if fit else 0, lost, cross,
                     -9999 if fiterr is None else fiterr,
                     -1 if hbest is None else hbest, hcnt, hseen, straight, hthick, cd_left))
    except Exception:
        pass


HISTORY_BUFFER_SIZE = 10
FIT_MODE_MAX_FRAMES = 3    # 3
LOST_CONFIRM_FRAMES = 3    # 3

# K230 ""(PD) F407 
#   
ERROR_PX_MAX = 320       # error_px/320  1
# (K230+F407)4~5
#    raw_error F407  omega  + D 
ERROR_SMOOTH_NUM = 100   # 100% = 
ERROR_SMOOTH_DEN = 100

# ----  F407 ----
# ABANDON cross detection (user request 2026-12-03): IGNORE_CROSS=True.
# Line following is a pure revert of the working version; no $CROSS, no
# flags.bit0. We still compute line_straight and report it on flags.bit2 so
# F407 can detect "curve finished -> straight" to trigger slow-down + camera.
IGNORE_CROSS         = True
CROSS_HOLD_MS        = 200
CROSS_REARM_FRAMES   = 5
CROSS_EVENT_HOLD_MS  = 300
# CD  2  2 
#   (hbest 6~8)/
CROSS_ARM_DELAY_MS   = 2000
# 
# HLINE_MIN_RUN must exceed the main line width, otherwise the vertical
# line itself is detected as a horizontal bar. MIN_LINE_POINTS=5 means the
# line is >=5 samples wide; log hbest is usually 8~9, so use 6.
HLINE_MIN_RUN        = 6      # px step 8 -> must be larger than line width
HLINE_MATCH_PX       = 24     # same bar y tolerance in real px
HLINE_MIN_FRAMES     = 3      # consecutive frames to confirm (3 @25fps ~120ms)
HLINE_JITTER_MAX     = 12     # max EMA jitter of bar y
HLINE_MAX_BANDS      = 3      # track up to 3 bars
# A true cross bar is THIN (few scan rows). A vertical/diagonal line is THICK
# (spans most of ROI height). Drop bands thicker than this.
HLINE_MAX_THICK_PX   = 48

# ----  + V3 ----
# $RUN / $RUN,<session> $STOP 
#  session  RUN  session 
RUN_TEXT_BUF = ""            #  AA55 
SESSION = 0                  # 0=

# ---- V3  RGB 640x480 ----
RING_SCAN_STEP = 8           # 
RING_ROI_BASE = (0, 100, 640, 260)   #  ROI ROI 
RING_MIN_PX = 24             # 
RING_STABLE_MS = 200         #  200ms 
RING_RESEND_MS = 100         # 
RING_REARM_MS = 500          # 
RING_CHROMA = 35             #  vs /

# session 
ring_event_id = 0            # uint16 
ring_candidate = None        # 
ring_candidate_ms = 0
ring_latched = False         #  ID
ring_latched_color = None
ring_last_tx_ms = 0
ring_last_seen_ms = 0        # 


# =====================================================
# 
# =====================================================
BASE_WIDTH = 640
BASE_HEIGHT = 480

BLACK_GRAY_THRESHOLD = 50       #  Otsu 

SCAN_X_STEP = 5
# line_x  MAX_LINE_JUMP_PX /
#   5
MAX_LINE_JUMP_PX = 120
LINE_REACQUIRE_FRAMES = 3   # N
LINE_COAST_MAX_FRAMES = 6   # NNone
# 3  center_x ()
#    ROI 
LINE_STRAIGHT_MAX_DRIFT_PX = 20
# A straight needs BOTH a near-vertical line AND small error. Mid-arc the car
# can be tangent (line looks vertical) but error is large -> refused as straight.
STRAIGHT_MAX_ERR_PX = 60
# The straightness scan runs on a tall ROI: far rows have a thin line, so
# require only 2 samples (10px) to count a row as having the line.
STRAIGHT_MIN_LINE_POINTS = 2
_last_line_x = None         # 
_reacquire_count = 0        # 
_reacquire_candidate = None # 
_coast_frames = 0           # 
SCAN_H_STEP = 8

MIN_LINE_POINTS = 5

#   ROI 
#    ROI + LINE_SPACE 
LINE_ROI_BASE = (60, 400, 520, 80)
# STRAIGHTNESS ROI: taller vertical span so a curve shows clear x drift.
STRAIGHT_ROI_BASE = (60, 150, 520, 330)
#  ROI (270,20,100,100) 
#    has_horizontal_line  False
#   ""
HORIZONTAL_ROI_BASE = (240, 60, 160, 360)
# 
_hline_best_count = 0
# 
_hline_tracks = []
_hline_selected = None

CALIB_CENTER_BASE = 320

# ---- Otsu PC  50 ----
#  = (R+2G+B)>>2
# CanMV get_histogram  RGB888    Otsu
GRAY_THRESH = 60                # Otsu 
OTSU_SAMPLE_ROI = (60, 300, 520, 180)   # +/
OTSU_STEP = 10                  # 10x10   936 
OTSU_INTERVAL = 4               #  4 EMA 
_otsu_cnt = 0
_otsu_thr = None


# =====================================================
# E 
# =====================================================
ERROR_GAIN_NUM = 25
ERROR_GAIN_DEN = 100

ERROR_FILTER_NUM = 20
ERROR_FILTER_DEN = 100

ERROR_MAX_STEP = 8   # 240mm/s 8


# =====================================================
# 
# =====================================================
DRAW_LINE_INFO = False   #  GUI  OSD/
HEADLESS = True          #  GUI 

rgb888p_size = [640, 480]   # launcher  PipeLine AI  640x480


# =====================================================
# 
# =====================================================
def crc8(data):
    """CRC8: poly=0x07 init=0x00  LEN~PAYLOAD"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


class Proto(object):
    """AA55  v1.0() + ()"""

    def __init__(self):
        self.seq = 0
        self.rx_state = 0        # 0AA 155 2LEN 3+CRC
        self.rx_len = 0
        self.rx_buf = bytearray()

    # ----  ----
    def _frame(self, cmd, payload=b""):
        self.seq = (self.seq + 1) & 0xFF
        body = bytes([len(payload), cmd, self.seq]) + payload
        return b"\xAA\x55" + body + bytes([crc8(body)])

    def error(self, error_px, flags):
        """0x22 ERROR:  i16(-320~320, = =) + flags u8
        K230 PD  F407 
        flags: bit0= bit1="""
        v = min(ERROR_PX_MAX, max(-ERROR_PX_MAX, int(error_px)))
        return self._frame(0x22, struct.pack("<hB", v, flags & 0xFF))

    def pong(self, ts, state):
        """0x2F PONG: ts u16, state u8"""
        return self._frame(0x2F, struct.pack("<HB", ts & 0xFFFF, state & 0xFF))

    def cross_text(self, n):
        """$CROSS,<n>\n"""
        return ("$CROSS,%d\n" % n).encode()

    # ----  [(cmd, payload), ...] ----
    def feed(self, data):
        out = []
        for b in data:
            if self.rx_state == 0:
                if b == 0xAA:
                    self.rx_state = 1
            elif self.rx_state == 1:
                if b == 0x55:
                    self.rx_state = 2
                elif b != 0xAA:
                    self.rx_state = 0
            elif self.rx_state == 2:
                if b > 32:               # LEN 
                    self.rx_state = 0
                else:
                    self.rx_len = b
                    self.rx_buf = bytearray()
                    self.rx_state = 3
            elif self.rx_state == 3:
                self.rx_buf.append(b)
                #  CMD(1)+SEQ(1)+PAYLOAD(len)+CRC(1) = len+3 
                if len(self.rx_buf) >= self.rx_len + 3:
                    self.rx_state = 0
                    cmd = self.rx_buf[0]
                    seq = self.rx_buf[1]
                    payload = bytes(self.rx_buf[2:2 + self.rx_len])
                    crc = self.rx_buf[2 + self.rx_len]
                    if crc == crc8(bytes([self.rx_len, cmd, seq]) + payload):
                        out.append((cmd, payload))
                    # CRC  0
        return out


# =====================================================
# E 
# =====================================================
def process_error(raw_error, last_error):
    if raw_error is None:
        return None

    raw_error = int(raw_error)
    last_error = int(last_error)

    target_error = raw_error * ERROR_GAIN_NUM // ERROR_GAIN_DEN

    filtered_error = last_error + (
        (target_error - last_error) * ERROR_FILTER_NUM // ERROR_FILTER_DEN
    )

    delta = filtered_error - last_error

    if delta > ERROR_MAX_STEP:
        filtered_error = last_error + ERROR_MAX_STEP
    elif delta < -ERROR_MAX_STEP:
        filtered_error = last_error - ERROR_MAX_STEP

    return int(filtered_error)


# =====================================================
# 
# =====================================================
def fit_virtual_error(history_buffer):
    if not history_buffer:
        return 0

    total_weight = 0
    weighted_sum = 0

    for i, error in enumerate(history_buffer):
        weight = i + 1
        weighted_sum += error * weight
        total_weight += weight

    return weighted_sum // total_weight


# =====================================================
# V3  RGB  R/G/B  None
# =====================================================
def ring_color_at(r, g, b):
    """ RGB LAB  RGB 
     'R'/'G'/'B'  None//"""
    mx = max(r, g, b)
    if mx < 90:
        return None
    mn = min(r, g, b)
    if mx - mn < RING_CHROMA:
        return None
    if r == mx and r - g >= RING_CHROMA and r - b >= RING_CHROMA:
        return "R"
    if g == mx and g - r >= RING_CHROMA and g - b >= RING_CHROMA:
        return "G"
    if b == mx and b - r >= RING_CHROMA and b - g >= RING_CHROMA:
        return "B"
    return None


def detect_ring_color(img, cam_w, cam_h, layout):
    """ ROIR/G/B None
    +ID/"""
    sx = cam_w / BASE_WIDTH
    sy = cam_h / BASE_HEIGHT
    rx, ry, rw, rh = RING_ROI_BASE
    x0 = max(0, min(cam_w - 1, int(rx * sx)))
    y0 = max(0, min(cam_h - 1, int(ry * sy)))
    x1 = max(x0 + 1, min(cam_w, int((rx + rw) * sx)))
    y1 = max(y0 + 1, min(cam_h, int((ry + rh) * sy)))
    counts = {"R": 0, "G": 0, "B": 0}
    step = RING_SCAN_STEP
    if layout == 0:              # img[c, y, x]
        for yy in range(y0, y1, step):
            for xx in range(x0, x1, step):
                c = ring_color_at(img[0, yy, xx], img[1, yy, xx], img[2, yy, xx])
                if c is not None:
                    counts[c] += 1
    else:                        # img[y, x, c]
        for yy in range(y0, y1, step):
            for xx in range(x0, x1, step):
                c = ring_color_at(img[yy, xx, 0], img[yy, xx, 1], img[yy, xx, 2])
                if c is not None:
                    counts[c] += 1
    best = max(counts, key=lambda k: counts[k])
    return best if counts[best] >= RING_MIN_PX else None


def reset_ring_session(session):
    """ session//ID """
    global SESSION, ring_event_id, ring_candidate, ring_candidate_ms
    global ring_latched, ring_latched_color, ring_last_tx_ms, ring_last_seen_ms
    SESSION = session
    ring_event_id = 0
    ring_candidate = None
    ring_candidate_ms = 0
    ring_latched = False
    ring_latched_color = None
    ring_last_tx_ms = 0
    ring_last_seen_ms = 0
    print(">>>  session=%d" % session)


def send_ring(event_id, color):
    """$RING,<session>,<event_id>,<color>\\n"""
    if not SESSION:
        return                   #  RING
    try:
        uart.write(("$RING,%d,%d,%s\n" % (SESSION, event_id & 0xFFFF, color)).encode())
    except Exception:
        pass


def update_ring_detector(detected, now_ms):
    """ 200ms  100ms  ID
     500ms """
    global ring_candidate, ring_candidate_ms, ring_latched, ring_latched_color
    global ring_last_tx_ms, ring_last_seen_ms, ring_event_id
    if detected is None:
        if ring_last_seen_ms and time.ticks_diff(now_ms, ring_last_seen_ms) >= RING_REARM_MS:
            ring_latched = False
            ring_latched_color = None
            ring_candidate = None
        return False
    ring_last_seen_ms = now_ms
    #  ID
    if ring_latched and detected == ring_latched_color:
        if time.ticks_diff(now_ms, ring_last_tx_ms) >= RING_RESEND_MS:
            send_ring(ring_event_id, ring_latched_color)
            ring_last_tx_ms = now_ms
        return False
    # 
    if ring_candidate != detected:
        ring_candidate = detected
        ring_candidate_ms = now_ms
        ring_latched = False
        return False
    if time.ticks_diff(now_ms, ring_candidate_ms) < RING_STABLE_MS:
        return False
    #  200ms ID 
    if ring_latched:
        return False
    ring_event_id = (ring_event_id + 1) & 0xFFFF
    ring_latched = True
    ring_latched_color = detected
    ring_last_tx_ms = now_ms
    send_ring(ring_event_id, detected)
    print(">>>  #%d =%s" % (ring_event_id, detected))
    return True


# =====================================================
# 
# =====================================================
def get_img_info(img):
    shape = img.shape

    if len(shape) == 3 and shape[0] == 3:
        cam_h = shape[1]
        cam_w = shape[2]
        layout = 0
        return cam_w, cam_h, layout

    if len(shape) == 3 and shape[2] == 3:
        cam_h = shape[0]
        cam_w = shape[1]
        layout = 1
        return cam_w, cam_h, layout

    return rgb888p_size[0], rgb888p_size[1], 0


def scale_roi(roi, sx, sy):
    x, y, w, h = roi

    return (
        int(x * sx),
        int(y * sy),
        int(w * sx),
        int(h * sy)
    )


def limit_roi(roi, cam_w, cam_h):
    x, y, w, h = roi

    if x < 0:
        x = 0
    if y < 0:
        y = 0

    if x >= cam_w:
        x = cam_w - 1
    if y >= cam_h:
        y = cam_h - 1

    if x + w > cam_w:
        w = cam_w - x
    if y + h > cam_h:
        h = cam_h - y

    if w < 1:
        w = 1
    if h < 1:
        h = 1

    return x, y, w, h


# =====================================================
# 
# =====================================================
def get_vertical_line_position_from_gray(img, roi, layout):
    x, y, w, h = roi

    scan_ys = [
        y + h * 2 // 3,
        y + h * 3 // 4,
        y + h * 7 // 8
    ]

    center_sum = 0
    weight_sum = 0

    x_end = x + w

    if layout == 0:
        for yy in scan_ys:
            in_run = False
            run_start = 0
            run_count = 0

            best_start = 0
            best_count = 0

            for xx in range(x, x_end, SCAN_X_STEP):
                r = int(img[0, yy, xx])
                g = int(img[1, yy, xx])
                b = int(img[2, yy, xx])

                gray = (r + (g << 1) + b) >> 2

                if gray < BLACK_GRAY_THRESHOLD:
                    if not in_run:
                        in_run = True
                        run_start = xx
                        run_count = 1
                    else:
                        run_count += 1
                else:
                    if in_run:
                        if run_count > best_count:
                            best_count = run_count
                            best_start = run_start

                    in_run = False
                    run_count = 0

            if in_run:
                if run_count > best_count:
                    best_count = run_count
                    best_start = run_start

            if best_count >= MIN_LINE_POINTS:
                center_x = best_start + (best_count * SCAN_X_STEP) // 2
                center_sum += center_x * best_count
                weight_sum += best_count

    else:
        for yy in scan_ys:
            in_run = False
            run_start = 0
            run_count = 0

            best_start = 0
            best_count = 0

            for xx in range(x, x_end, SCAN_X_STEP):
                r = int(img[yy, xx, 0])
                g = int(img[yy, xx, 1])
                b = int(img[yy, xx, 2])

                gray = (r + (g << 1) + b) >> 2

                if gray < BLACK_GRAY_THRESHOLD:
                    if not in_run:
                        in_run = True
                        run_start = xx
                        run_count = 1
                    else:
                        run_count += 1
                else:
                    if in_run:
                        if run_count > best_count:
                            best_count = run_count
                            best_start = run_start

                    in_run = False
                    run_count = 0

            if in_run:
                if run_count > best_count:
                    best_count = run_count
                    best_start = run_start

            if best_count >= MIN_LINE_POINTS:
                center_x = best_start + (best_count * SCAN_X_STEP) // 2
                center_sum += center_x * best_count
                weight_sum += best_count

    if weight_sum <= 0:
        return None

    return center_sum // weight_sum


def get_line_centers_per_row(img, roi, layout):
    """Sample line center x over a TALL vertical span for straightness test.

    Bottom-only 3 rows are too close (a curve still looks vertical there).
    Sample 6 rows spread across most of the image height so a curve shows
    clear horizontal drift, while a straight shows nearly constant x.
    """
    x, y, w, h = roi
    # spread scan rows across the full ROI height (not just bottom)
    scan_ys = [
        y + h * 1 // 6, y + h * 2 // 6, y + h * 3 // 6,
        y + h * 4 // 6, y + h * 5 // 6, y + h * 6 // 6 - 1,
    ]
    x_end = x + w
    centers = []

    for yy in scan_ys:
        if yy < 0:
            yy = 0
        in_run = False
        run_start = 0
        run_count = 0
        best_start = 0
        best_count = 0

        for xx in range(x, x_end, SCAN_X_STEP):
            if layout == 0:
                r = int(img[0, yy, xx])
                g = int(img[1, yy, xx])
                b = int(img[2, yy, xx])
            else:
                r = int(img[yy, xx, 0])
                g = int(img[yy, xx, 1])
                b = int(img[yy, xx, 2])
            gray = (r + (g << 1) + b) >> 2

            if gray < BLACK_GRAY_THRESHOLD:
                if not in_run:
                    in_run = True
                    run_start = xx
                    run_count = 1
                else:
                    run_count += 1
            else:
                if in_run:
                    if run_count > best_count:
                        best_count = run_count
                        best_start = run_start
                in_run = False
                run_count = 0

        if in_run and run_count > best_count:
            best_count = run_count
            best_start = run_start

        if best_count >= STRAIGHT_MIN_LINE_POINTS:
            centers.append(best_start + (best_count * SCAN_X_STEP) // 2)
        else:
            centers.append(None)

    return centers


def is_line_near_vertical(centers):
    """Straight requires: the line is visible across MOST of the tall span
    (a real straight spans the whole frame; on a curve the line exits the
    side so upper rows are None), AND horizontal drift is small."""
    total = len(centers)
    valid = [c for c in centers if c is not None]
    # need line present in >= 5 of 6 rows; curves drop upper rows -> refused
    if len(valid) < 5 or total < 6:
        return False
    return max(valid) - min(valid) <= LINE_STRAIGHT_MAX_DRIFT_PX


def get_horizontal_bands(img, roi, layout, line_x=None):
    """ HLINE_MAX_BANDS 

    
     run 
    """
    global _hline_best_count
    x, y, w, h = roi
    x_end = x + w
    y_end = y + h
    max_samples = (w + SCAN_H_STEP - 1) // SCAN_H_STEP  # 

    rows = []
    best_run = 0
    for yy in range(y, y_end, SCAN_H_STEP):
        run = 0
        run_start = -1
        row_best = 0
        best_start = -1
        best_end = -1
        for xx in range(x, x_end, SCAN_H_STEP):
            if layout == 0:
                r = int(img[0, yy, xx])
                g = int(img[1, yy, xx])
                b = int(img[2, yy, xx])
            else:
                r = int(img[yy, xx, 0])
                g = int(img[yy, xx, 1])
                b = int(img[yy, xx, 2])
            gray = (r + (g << 1) + b) >> 2

            if gray < BLACK_GRAY_THRESHOLD:
                if run == 0:
                    run_start = xx
                run += 1
                if run > row_best:
                    row_best = run
                    best_start = run_start
                    best_end = xx
            else:
                run = 0
                run_start = -1

        if row_best > best_run:
            best_run = row_best
        # 
        crosses_line = True
        if line_x is not None:
            crosses_line = (best_start - SCAN_H_STEP * 2 <= line_x <=
                            best_end + SCAN_H_STEP * 2)
        #  =  1~2 3 
        if (row_best >= HLINE_MIN_RUN and row_best < max_samples and
                crosses_line):
            rows.append((yy, row_best))

    _hline_best_count = best_run

    #  1~3 
    bands = []
    for yy, strength in rows:
        if bands and yy - bands[-1]["y_last"] <= SCAN_H_STEP * 2:
            band = bands[-1]
            band["y_last"] = yy
            band["y_sum"] += yy
            band["n"] += 1
            if strength > band["strength"]:
                band["strength"] = strength
                band["y"] = yy
        else:
            bands.append({"y": yy, "strength": strength, "y_last": yy,
                          "y_first": yy, "y_sum": yy, "n": 1})

    # THICKNESS FILTER: a real cross bar is thin (few scan rows). A vertical
    # line scanned row-by-row yields qualifying rows across the whole ROI and
    # merges into one THICK band -> drop it. This is the main guard against
    # the vertical line / curve diagonal being mistaken as a cross bar.
    thin = []
    for b in bands:
        b["thick"] = b["y_last"] - b["y_first"]
        if b["thick"] <= HLINE_MAX_THICK_PX:
            thin.append(b)
    bands = thin

    bands.sort(key=lambda b: b["strength"], reverse=True)
    return bands[:HLINE_MAX_BANDS]


def get_horizontal_line_from_gray(img, roi, layout):
    """ y None"""
    bands = get_horizontal_bands(img, roi, layout)
    return bands[0]["y"] if bands else None


def update_hline_tracker(bands, now_ms, line_valid):
    """

     True ""
    """
    global _hline_tracks, _hline_selected
    matched = [False] * len(_hline_tracks)

    for band in bands:
        best_i = -1
        best_d = HLINE_MATCH_PX + 1
        for i, track in enumerate(_hline_tracks):
            d = abs(band["y"] - track["y"])
            if d <= HLINE_MATCH_PX and d < best_d:
                best_i = i
                best_d = d
        if best_i >= 0:
            track = _hline_tracks[best_i]
            matched[best_i] = True
            track["y"] = int(0.7 * track["y"] + 0.3 * band["y"])
            track["seen"] += 1
            track["consecutive"] += 1
            if line_valid:
                track["valid"] += 1
            track["strength"] = int(0.7 * track["strength"] + 0.3 * band["strength"])
            track["jitter"] = 0.7 * track["jitter"] + 0.3 * best_d
            track["last_ms"] = now_ms
            track["miss"] = 0
        else:
            _hline_tracks.append({
                "y": band["y"], "seen": 1, "consecutive": 1,
                "valid": 1 if line_valid else 0,
                "strength": band["strength"], "jitter": 0.0,
                "start_ms": now_ms, "last_ms": now_ms, "miss": 0,
            })

    for i in range(len(_hline_tracks) - 1, -1, -1):
        track = _hline_tracks[i]
        if track["last_ms"] == now_ms:
            continue                      # /
        if not matched[i]:
            track["miss"] += 1
            track["consecutive"] = 0
        if track["miss"] >= CROSS_REARM_FRAMES or now_ms - track["last_ms"] > 500:
            _hline_tracks.pop(i)

    best = None
    for track in _hline_tracks:
        if (track["consecutive"] >= HLINE_MIN_FRAMES and
                track["jitter"] <= HLINE_JITTER_MAX and
                track["strength"] >= HLINE_MIN_RUN and
                now_ms - track["last_ms"] <= 100):
            if best is None or track["strength"] > best["strength"]:
                best = track
    _hline_selected = best
    # CROSS only valid when the line is near vertical (straight section).
    # A cross never appears on a curve; on curves the diagonal line mimics a
    # horizontal bar, so gate the whole decision on line_valid (straightness).
    if not line_valid:
        return False
    return best is not None


# =====================================================
#  Otsu  (R+2G+B)>>2
# =====================================================
def compute_otsu_threshold(img, roi, layout):
    """ +  Otsu"""
    x, y, w, h = roi
    hist = [0] * 256
    n = 0
    for yy in range(y, y + h, OTSU_STEP):
        if yy >= img.height():
            break
        for xx in range(x, x + w, OTSU_STEP):
            if xx >= img.width():
                break
            if layout == 0:
                r = int(img[0, yy, xx])
                g = int(img[1, yy, xx])
                b = int(img[2, yy, xx])
                gray = (r + (g << 1) + b) >> 2
            else:
                gray = int(img[yy, xx])
            hist[gray] += 1
            n += 1

    if n == 0:
        return GRAY_THRESH

    sum_all = 0
    for i in range(256):
        sum_all += i * hist[i]

    sum_b = 0
    w_b = 0
    best_var = -1
    thr = GRAY_THRESH
    for i in range(256):
        w_b += hist[i]
        if w_b == 0:
            continue
        w_f = n - w_b
        if w_f == 0:
            break
        sum_b += i * hist[i]
        m_b = sum_b / w_b
        m_f = (sum_all - sum_b) / w_f
        d = m_b - m_f
        var = w_b * w_f * d * d
        if var > best_var:
            best_var = var
            thr = i
    return thr


def update_threshold(img, layout):
    """ Otsu + EMA  BLACK_GRAY_THRESHOLD"""
    global _otsu_cnt, _otsu_thr, BLACK_GRAY_THRESHOLD
    _otsu_cnt += 1
    if _otsu_thr is not None and _otsu_cnt % OTSU_INTERVAL != 0:
        return
    try:
        thr = compute_otsu_threshold(img, OTSU_SAMPLE_ROI, layout)
        _otsu_thr = thr if _otsu_thr is None else int(0.7 * _otsu_thr + 0.3 * thr)
        BLACK_GRAY_THRESHOLD = _otsu_thr
    except Exception:
        if _otsu_thr is None:
            BLACK_GRAY_THRESHOLD = GRAY_THRESH


def get_line_state(img, cam_w, cam_h, layout):
    """ 
     ROI error = line_x - 
     ROI/LINE_SPACE """
    sx = cam_w / BASE_WIDTH
    sy = cam_h / BASE_HEIGHT

    line_roi = limit_roi(scale_roi(LINE_ROI_BASE, sx, sy), cam_w, cam_h)
    straight_roi = limit_roi(scale_roi(STRAIGHT_ROI_BASE, sx, sy), cam_w, cam_h)
    horizontal_roi = limit_roi(scale_roi(HORIZONTAL_ROI_BASE, sx, sy), cam_w, cam_h)

    line_x = get_vertical_line_position_from_gray(img, line_roi, layout)

    # 
    # /
    #        N 
    global _last_line_x, _reacquire_count, _reacquire_candidate, _coast_frames
    if line_x is None:
        #  _last_line_x 
        _reacquire_count = 0
        _reacquire_candidate = None
        _coast_frames += 1
        if _last_line_x is not None and _coast_frames <= LINE_COAST_MAX_FRAMES:
            line_x = _last_line_x   # 
        else:
            line_x = None           # F407 
            _last_line_x = None
    else:
        _coast_frames = 0
        if _last_line_x is not None and abs(line_x - _last_line_x) <= MAX_LINE_JUMP_PX:
            #   
            _last_line_x = line_x
            _reacquire_count = 0
            _reacquire_candidate = None
        else:
            #  or   N 
            if (_reacquire_candidate is not None and
                    abs(line_x - _reacquire_candidate) <= MAX_LINE_JUMP_PX // 2):
                _reacquire_count += 1
            else:
                _reacquire_count = 1
            _reacquire_candidate = line_x
            if _reacquire_count >= LINE_REACQUIRE_FRAMES:
                _last_line_x = line_x   # 
                _reacquire_count = 0
                _reacquire_candidate = None
            else:
                line_x = _last_line_x   # 

    # Cross detection abandoned: skip horizontal-band scan to save CPU/fps.
    if IGNORE_CROSS:
        hline_bands = []
    else:
        hline_bands = get_horizontal_bands(img, horizontal_roi, layout, line_x)
    horizontal_line_y = hline_bands[0]["y"] if hline_bands else None

    # line near vertical AND error small.
    # A curve mid-arc can still look vertical (car tangent) but error is large,
    # so require |error| small too -- this refuses "half-way through an arc".
    line_centers = get_line_centers_per_row(img, straight_roi, layout)
    line_straight = is_line_near_vertical(line_centers)

    place = 1 if line_x is None else 0
    error = None if line_x is None else int((line_x - CALIB_CENTER_BASE * sx) / sx)
    if error is None or abs(error) > STRAIGHT_MAX_ERR_PX:
        line_straight = False

    return {
        "line_x": line_x,
        "error": error,
        "place": place,
        "line_straight": line_straight,
        "horizontal_line_y": horizontal_line_y,
        "hline_best": _hline_best_count,
        "hline_bands": hline_bands,
        "hline_count": len(hline_bands),
        "line_roi": line_roi,
        "horizontal_roi": horizontal_roi,
        "sx": sx,
        "sy": sy,
        # ---- /----
        "left_x": None,
        "right_x": None,
        "Ld": 999 if place else 0,
        "Rd": 999 if place else 0,
        "virtual_mid": line_x,
        "left_roi": line_roi,
        "right_roi": line_roi
    }


# =====================================================
# 
# =====================================================
def draw_line_info(
    osd_img,
    line_state,
    cam_w,
    cam_h,
    display_w,
    display_h,
    fps,
    cross_event,
    fit_mode_active,
    fit_error,
    place
):
    dx = display_w / cam_w
    dy = display_h / cam_h

    def mx(v):
        return int(v * dx)

    def my(v):
        return int(v * dy)

    def mroi(roi):
        x, y, w, h = roi
        return (
            mx(x),
            my(y),
            mx(w),
            my(h)
        )

    left_roi = line_state["line_roi"]
    right_roi = line_state["line_roi"]      # left/right  ROI
    horizontal_roi = line_state["horizontal_roi"]

    left_x = line_state["left_x"]
    right_x = line_state["right_x"]
    virtual_mid = line_state["virtual_mid"]
    horizontal_line_y = line_state["horizontal_line_y"]

    error = line_state["error"]
    raw_error = line_state.get("raw_error", None)

    Ld = line_state["Ld"]
    Rd = line_state["Rd"]

    screen_center = cam_w // 2
    calib_center = int(CALIB_CENTER_BASE * line_state["sx"])

    osd_img.draw_rectangle(mroi(left_roi), (255, 0, 0), 2)
    osd_img.draw_rectangle(mroi(horizontal_roi), (255, 255, 0), 1)

    osd_img.draw_line(mx(screen_center), 0, mx(screen_center), display_h, (0, 255, 0), 1)
    osd_img.draw_line(mx(calib_center), 0, mx(calib_center), display_h, (0, 255, 255), 2)

    if left_x is not None:
        osd_img.draw_line(
            mx(left_x),
            my(left_roi[1]),
            mx(left_x),
            my(left_roi[1] + left_roi[3]),
            (255, 255, 0),
            2
        )

    if right_x is not None:
        osd_img.draw_line(
            mx(right_x),
            my(right_roi[1]),
            mx(right_x),
            my(right_roi[1] + right_roi[3]),
            (255, 255, 0),
            2
        )

    if virtual_mid is not None:
        osd_img.draw_line(
            mx(virtual_mid),
            my(left_roi[1]),
            mx(virtual_mid),
            display_h,
            (0, 0, 255),
            2
        )

    if horizontal_line_y is not None:
        osd_img.draw_line(
            0,
            my(horizontal_line_y),
            display_w,
            my(horizontal_line_y),
            (255, 0, 255),
            2
        )

    osd_img.draw_string_advanced(
        0,
        20,
        28,
        "E: {}".format(error if error is not None else "--"),
        (255, 255, 255)
    )

    osd_img.draw_string_advanced(
        0,
        58,
        22,
        "RawE: {}".format(raw_error if raw_error is not None else "--"),
        (200, 200, 200)
    )

    osd_img.draw_string_advanced(
        0,
        88,
        22,
        "THR: {}  X: {}".format(BLACK_GRAY_THRESHOLD,
                                line_state["line_x"] if line_state["line_x"] is not None else "--"),
        (0, 255, 255)
    )

    osd_img.draw_string_advanced(
        0,
        118,
        22,
        "FPS: {:.1f}".format(fps),
        (255, 255, 255)
    )

    h_text = "H-Line: YES" if horizontal_line_y is not None else "H-Line: NO"

    osd_img.draw_string_advanced(
        0,
        148,
        22,
        h_text,
        (255, 0, 255)
    )

    if cross_event:
        cross_text = "CROSS: EVENT!"
        cross_color = (255, 0, 255)
    else:
        cross_text = "CROSS: --"
        cross_color = (128, 128, 128)

    osd_img.draw_string_advanced(
        0,
        178,
        22,
        cross_text,
        cross_color
    )

    if fit_mode_active:
        fit_text = "FIT MODE: ACTIVE (E: {})".format(fit_error)
        fit_color = (255, 165, 0)
    else:
        fit_text = "FIT MODE: INACTIVE"
        fit_color = (128, 128, 128)

    osd_img.draw_string_advanced(
        0,
        238,
        22,
        fit_text,
        fit_color
    )

    if place == 1:
        place_text = "LINE: LOST"
        place_color = (255, 0, 0)
    else:
        place_text = "LINE: OK"
        place_color = (0, 255, 0)

    osd_img.draw_string_advanced(
        0,
        268,
        22,
        place_text,
        place_color
    )


# =====================================================
#  try/while/finally  4 
# =====================================================
def run_refcar(pl, uart, proto):
    try:
        #  pl/uart  launcher GUI  create/deinit/destroy

        display_size = pl.get_display_size()
        display_w = display_size[0]
        display_h = display_size[1]

        clock = time.clock()

        frame_count = 0
        last_valid_error = 0
        lost_count = 0

        cam_w = rgb888p_size[0]
        cam_h = rgb888p_size[1]
        layout = 0

        last_uart_send_time = time.ticks_ms()

        #  $RUN 
        global RUN_TEXT_BUF
        running = False
        cross_count = 0          # 

        #  0.2 
        cross_start_ms = 0       # 0=
        cross_rearm = 0          # 
        cross_armed = True       # 
        cross_event_until = 0    # flags.bit0 
        cross_track = None       # 
        # CD +  2s  2s 
        #    session  $RUN  500ms 
        cross_cd_start_ms = 0     # 0= $RUN  time.ticks_ms()
        cross_last_fire_ms = 0    # 0= $RUN  start 
        cd_left = 0               #  CD(ms)

        # 0x20 CTRL
        paused = False

        error_history = []
        fit_mode_active = False
        fit_mode_frames = 0
        current_fit_error = 0
        smooth_error_px = 0   # 

        while True:
            #   launcher GUI 
            if not HEADLESS:
                point = tp.read(1)
                if len(point):
                    tpt = point[0]
                    if tpt.event == TOUCH.EVENT_DOWN and tpt.x < 100 and tpt.y < 100:
                        print(" launcher")
                        raise KeyboardInterrupt

            # ---- / $RUN ----
            if not running:
                try:
                    rx_idle = uart.read()
                except Exception:
                    rx_idle = None
                if rx_idle:
                    RUN_TEXT_BUF += rx_idle.decode("utf-8", "ignore")
                    while "\n" in RUN_TEXT_BUF:
                        ln, RUN_TEXT_BUF = RUN_TEXT_BUF.split("\n", 1)
                        ln = ln.strip()
                        if ln == "$RUN" or ln.startswith("$RUN,"):
                            # V3: $RUN,<session> $RUN session=0
                            new_session = 0
                            if ln != "$RUN":
                                try:
                                    new_session = int(ln.split(",")[1]) & 0xFFFFFFFF
                                except (ValueError, IndexError):
                                    new_session = 0
                            if new_session and new_session != SESSION:
                                reset_ring_session(new_session)
                            running = True
                            cross_armed = True
                            cross_start_ms = 0
                            cross_rearm = 0
                            cross_track = None
                            # CD "" session  $RUN 
                            if cross_cd_start_ms == 0:
                                cross_cd_start_ms = time.ticks_ms()
                                cross_last_fire_ms = cross_cd_start_ms
                                # 
                                # _hline_selected  tracker 
                                _hline_tracks[:] = []
                                print(">>> CD  %dms " % CROSS_ARM_DELAY_MS)
                            print(">>> $RUN  session=%d ( %d)" % (SESSION, cross_count))
                        elif ln == "$STOP":
                            # V3: STOP  ID 
                            running = False
                            print(">>> $STOP session=%d" % SESSION)
                time.sleep_ms(5)
                continue

            # ---- 0x20 CTRL / 0x3F PING PONG /  $RUN/$STOP----
            try:
                rx = uart.read()
            except Exception:
                rx = None
            if rx:
                #  $STOP 
                RUN_TEXT_BUF += rx.decode("utf-8", "ignore")
                while "\n" in RUN_TEXT_BUF:
                    ln, RUN_TEXT_BUF = RUN_TEXT_BUF.split("\n", 1)
                    ln = ln.strip()
                    if ln == "$RUN" or ln.startswith("$RUN,"):
                        new_session = 0
                        if ln != "$RUN":
                            try:
                                new_session = int(ln.split(",")[1]) & 0xFFFFFFFF
                            except (ValueError, IndexError):
                                new_session = 0
                        if new_session and new_session != SESSION:
                            reset_ring_session(new_session)
                        print(">>> $RUN (session=%d)" % SESSION)
                    elif ln == "$STOP":
                        running = False
                        print(">>> $STOP  session=%d " % SESSION)
                for cmd, payload in proto.feed(rx):
                    if cmd == 0x20 and len(payload) >= 1:
                        if payload[0] == 1:
                            paused = True
                            print("CTRL: ")
                        elif payload[0] == 2:
                            paused = False
                            print("CTRL: ")
                        elif payload[0] == 3:
                            last_valid_error = 0
                            smooth_error_px = 0
                            error_history = []
                            lost_count = 0
                            print("CTRL: ")
                    elif cmd == 0x3F:
                        ts = struct.unpack("<H", payload[:2])[0] if len(payload) >= 2 else 0
                        try:
                            uart.write(proto.pong(ts, 1))
                        except Exception:
                            pass

            clock.tick()
            frame_count += 1

            img = pl.get_frame()

            if frame_count == 1:
                cam_w, cam_h, layout = get_img_info(img)
                print("Image size:", cam_w, cam_h, "layout:", layout)

            try:
                pl.osd_img.clear()
            except Exception:
                pass

            # -----------------------------
            # 1. Otsu  +  ROI
            # -----------------------------
            update_threshold(img, layout)
            line_state = get_line_state(img, cam_w, cam_h, layout)
            now_ms = time.ticks_ms()
            # ()
            #    ROI 
            #   3  center_x  <= 
            line_valid = (line_state["line_x"] is not None and
                          line_state["place"] == 0 and
                          line_state["line_straight"])
            has_horizontal_line = update_hline_tracker(
                line_state["hline_bands"], now_ms, line_valid)

            place = line_state["place"]

            raw_error = line_state["error"]
            line_state["raw_error"] = raw_error

            line_error = process_error(raw_error, last_valid_error)

            # -----------------------------
            # 2.  turn_state 
            # -----------------------------
            if line_error is not None:
                last_valid_error = line_error
                lost_count = 0
                send_error = line_error
                line_state["error"] = line_error

                error_history.append(line_error)
                if len(error_history) > HISTORY_BUFFER_SIZE:
                    error_history.pop(0)

                fit_mode_active = False
                fit_mode_frames = 0

            else:
                lost_count += 1

                #  LOST_CONFIRM_FRAMES 
                #   
                if (
                    place == 1 and
                    lost_count == LOST_CONFIRM_FRAMES and
                    not fit_mode_active and
                    USE_LAST_ERROR_WHEN_LOST
                ):
                    fit_mode_active = True
                    fit_mode_frames = 0
                    current_fit_error = fit_virtual_error(error_history)
                    print("", current_fit_error)

                if fit_mode_active:
                    fit_mode_frames += 1

                    if fit_mode_frames > FIT_MODE_MAX_FRAMES:
                        fit_mode_active = False
                        send_error = 0
                        line_state["error"] = 0
                        print("")
                    else:
                        send_error = current_fit_error
                        line_state["error"] = current_fit_error

                else:
                    if USE_LAST_ERROR_WHEN_LOST and lost_count <= MAX_LOST_KEEP_FRAMES:
                        send_error = last_valid_error
                        line_state["error"] = last_valid_error
                    else:
                        send_error = 0
                        line_state["error"] = 0

            # -----------------------------
            # 2.5 V3  RGB + /
            #     error_px  F407 
            # -----------------------------
            if SESSION:
                detected_ring = detect_ring_color(img, cam_w, cam_h, layout)
                update_ring_detector(detected_ring, now_ms)

            # -----------------------------
            # 3.  300ms
            # -----------------------------
            # CD  2s  2s 
            #   cross_cd_start_ms=0  $RUN
            cd_left = 0
            if cross_cd_start_ms:
                cd_left = max(
                    CROSS_ARM_DELAY_MS - time.ticks_diff(now_ms, cross_cd_start_ms),
                    CROSS_ARM_DELAY_MS - time.ticks_diff(now_ms, cross_last_fire_ms))
                if cd_left < 0:
                    cd_left = 0

            if IGNORE_CROSS:
                #  cross_rearm self-stop
                #    $CROSSflags.bit0 
                cross_start_ms = 0
                cross_event_until = 0
                cross_track = None
            elif cd_left > 0:
                # CD 
                cross_start_ms = 0
                cross_track = None
            elif has_horizontal_line:
                cross_rearm = 0
                # 
                selected = _hline_selected
                if selected is not cross_track:
                    cross_track = selected
                    cross_start_ms = now_ms
                # "3+" 200ms 
                #    360mm/s 
                if cross_armed and cross_track is not None:
                    cross_armed = False
                    cross_count += 1
                    cross_event_until = now_ms + CROSS_EVENT_HOLD_MS
                    cross_last_fire_ms = now_ms   #  2  CD
                    print(">>>  #%d  y=%d run=%d seen=%d jitter=%.1f"
                          % (cross_count, selected["y"], selected["strength"],
                             selected["seen"], selected["jitter"]))
                    #  $CROSS 
                    #   2026-12-03 10:50  proto.error(0,0x01)
                    #    error=0  F407 
                    #    F407 
                    try:
                        uart.write(proto.cross_text(1))  # 1""9
                    except Exception:
                        pass
                    #  STEER
            else:
                cross_start_ms = 0
                cross_track = None
                if not cross_armed:
                    cross_rearm += 1
                    if cross_rearm >= CROSS_REARM_FRAMES:
                        cross_armed = True
                        print("")

            cross_event = 1 if time.ticks_diff(cross_event_until, time.ticks_ms()) > 0 else 0

            # -----------------------------
            # 4. K230 ""
            #    error_px = (-320~320)
            #    PD  F407  STEER_P/D 
            #     -> 0
            # -----------------------------
            if raw_error is not None:
                target_px = raw_error
                smooth_error_px += (target_px - smooth_error_px) * ERROR_SMOOTH_NUM // ERROR_SMOOTH_DEN
            else:
                smooth_error_px = 0
            if smooth_error_px > ERROR_PX_MAX:
                smooth_error_px = ERROR_PX_MAX
            elif smooth_error_px < -ERROR_PX_MAX:
                smooth_error_px = -ERROR_PX_MAX
            latest_error_px = int(smooth_error_px)
            # flags: bit0=cross(always 0 now), bit1=lost, bit2=straight
            latest_flags = (1 if cross_event else 0) | (2 if place == 1 else 0)
            if line_state["line_straight"]:
                latest_flags |= 4

            # SD /
            # 6 steer  error_px
            debug_log(now_ms, clock.fps(), line_state["line_x"],
                      raw_error, send_error, latest_error_px, place,
                      latest_flags, BLACK_GRAY_THRESHOLD,
                      fit_mode_active, lost_count, cross_event,
                      current_fit_error, line_state["hline_best"],
                      line_state["hline_count"],
                      _hline_selected["seen"] if _hline_selected else 0,
                      1 if line_state["line_straight"] else 0,
                      _hline_selected["thick"] if _hline_selected else 0,
                      cd_left)

            # -----------------------------
            # 5. 
            # -----------------------------
            if DRAW_LINE_INFO:
                draw_line_info(
                    pl.osd_img,
                    line_state,
                    cam_w,
                    cam_h,
                    display_w,
                    display_h,
                    clock.fps(),
                    cross_event,
                    fit_mode_active,
                    current_fit_error,
                    place
                )

            pl.show_image()

            # -----------------------------
            # 6. 20ms AA55 0x22 STEER
            # -----------------------------
            current_time = time.ticks_ms()
            if time.ticks_diff(current_time, last_uart_send_time) >= UART_SEND_INTERVAL_MS:
                if not paused:
                    send_frame = proto.error(latest_error_px, latest_flags)
                    try:
                        uart.write(send_frame)
                    except Exception:
                        pass

                    if PRINT_DEBUG:
                        print(
                            "error_px:",
                            latest_error_px,
                            "flags:",
                            latest_flags,
                            "raw_error:",
                            raw_error,
                            "send_error:",
                            send_error,
                            "fit_mode:",
                            fit_mode_active,
                            "frame:",
                            send_frame.hex()
                        )

                last_uart_send_time = current_time

                if frame_count % 20 == 0:
                    gc.collect()

    except KeyboardInterrupt:
        print("\n")

    except Exception as e:
        print("", e)

    finally:
        #  uart/pl  launcher  App  deinit/destroy launcher 
        print("")

# =====================================================
# GUI  v7.1 launcher  +  + 
# =====================================================
class App(BaseApp):
    def __init__(self, app_manager):
        try:
            with open("/sdcard/apps/line_follow/icon.png", 'rb') as f:
                bg_image_cache = f.read()
                img_bg = lv.img_dsc_t({
                    'data_size': len(bg_image_cache),
                    'data': bg_image_cache
                })
        except Exception:
            img_bg = None
        self.app_manager = app_manager
        self.config = app_manager.config
        self.text_config = app_manager.text_config
        super().__init__(app_manager, name="", icon=img_bg)
        self.uart = getattr(app_manager, "uart", None)
        self.pl = app_manager.pl

    def initialize(self):
        #  2026-11-25 /
        self._on_start(None)

    def _on_start(self, evt):
        try:
            #   launcher  Display 2026-11-25 
            #    Debug  Display.show_image  NameError
            #    run_refcar OSD  pl.osd_img Display
            proto = Proto()
            run_refcar(self.pl, self.uart, proto)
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
                    width=480, height=300)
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

    def deinitialize(self):
        gc.collect()
