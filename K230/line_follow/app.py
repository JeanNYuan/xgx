# Line camera: raw pixel-error sensor only. F407 owns the steering PID.
# Text STOP keeps streaming; cross/straight parking and extra PD paths are removed.
# Optional compact CSV is disabled. Physical ROI/Otsu calibration is unchanged.
import lvgl as lv
import os, sys, gc, time, _thread, struct
from ybMain.base_app import BaseApp
from machine import TOUCH
import image
from media.sensor import *
from media.display import *
from media.media import *
try:
    tp = TOUCH(0)
except Exception:
    tp = None
UART_SEND_INTERVAL_MS = 20
DEBUG_LOG_ENABLE = False
DEBUG_LOG_PATH = '/sdcard/line_debug.csv'
DEBUG_LOG_INTERVAL = 50
_debug_log_init = False
_debug_log_last = 0

def debug_log(now_ms, line_x, error_px, flags, threshold):
    """Optional compact CSV; no obsolete cross/fit/controller columns."""
    global _debug_log_init, _debug_log_last
    if not DEBUG_LOG_ENABLE or time.ticks_diff(now_ms, _debug_log_last) < DEBUG_LOG_INTERVAL:
        return
    _debug_log_last = now_ms
    try:
        with open(DEBUG_LOG_PATH, 'a' if _debug_log_init else 'w') as f:
            if not _debug_log_init:
                f.write('t_ms,line_x,error_px,flags,threshold\n')
            f.write('%d,%d,%d,%d,%d\n' % (now_ms, -1 if line_x is None else line_x, error_px, flags, threshold))
            _debug_log_init = True
    except Exception:
        pass
ERROR_PX_MAX = 320
SESSION = 0
RING_SCAN_STEP = 8
RING_ROI_BASE = (0, 100, 640, 260)
RING_MIN_PX = 24
RING_STABLE_MS = 200
RING_RESEND_MS = 100
RING_REARM_MS = 500
RING_CHROMA = 35
ring_event_id = 0
ring_candidate = None
ring_candidate_ms = 0
ring_latched = False
ring_latched_color = None
ring_last_tx_ms = 0
ring_last_seen_ms = 0
BASE_WIDTH = 640
BASE_HEIGHT = 480
BLACK_GRAY_THRESHOLD = 50
SCAN_X_STEP = 5
MAX_LINE_JUMP_PX = 120
LINE_REACQUIRE_FRAMES = 3
LINE_COAST_MAX_FRAMES = 6
_last_line_x = None
_reacquire_count = 0
_reacquire_candidate = None
_coast_frames = 0
SCAN_H_STEP = 8
MIN_LINE_POINTS = 5
LINE_ROI_BASE = (60, 400, 520, 80)
CALIB_CENTER_BASE = 320
GRAY_THRESH = 60
OTSU_SAMPLE_ROI = (60, 300, 520, 180)
OTSU_STEP = 10
OTSU_INTERVAL = 4
_otsu_cnt = 0
_otsu_thr = None
HEADLESS = True
rgb888p_size = [640, 480]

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
    """AA55  v1.0() + ()"""

    def __init__(self):
        self.seq = 0
        self.rx_state = 0
        self.rx_len = 0
        self.rx_buf = bytearray()

    def _frame(self, cmd, payload=b''):
        self.seq = self.seq + 1 & 255
        body = bytes([len(payload), cmd, self.seq]) + payload
        return b'\xaaU' + body + bytes([crc8(body)])

    def error(self, error_px, flags):
        """0x22 ERROR:  i16(-320~320, = =) + flags u8
        K230 PD  F407 
        flags: bit0= bit1="""
        v = min(ERROR_PX_MAX, max(-ERROR_PX_MAX, int(error_px)))
        return self._frame(34, struct.pack('<hB', v, flags & 255))

    def pong(self, ts, state):
        """0x2F PONG: ts u16, state u8"""
        return self._frame(47, struct.pack('<HB', ts & 65535, state & 255))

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
                    payload = bytes(self.rx_buf[2:2 + self.rx_len])
                    crc = self.rx_buf[2 + self.rx_len]
                    if crc == crc8(bytes([self.rx_len, cmd, seq]) + payload):
                        out.append((cmd, payload))
        return out

def ring_color_at(r, g, b):
    """ RGB LAB  RGB 
     'R'/'G'/'B'  None//"""
    mx = max(r, g, b)
    if mx < 90:
        return None
    mn = min(r, g, b)
    if mx - mn < RING_CHROMA:
        return None
    if r == mx and r - g >= RING_CHROMA and (r - b >= RING_CHROMA):
        return 'R'
    if g == mx and g - r >= RING_CHROMA and (g - b >= RING_CHROMA):
        return 'G'
    if b == mx and b - r >= RING_CHROMA and (b - g >= RING_CHROMA):
        return 'B'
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
    counts = {'R': 0, 'G': 0, 'B': 0}
    step = RING_SCAN_STEP
    if layout == 0:
        for yy in range(y0, y1, step):
            for xx in range(x0, x1, step):
                c = ring_color_at(img[0, yy, xx], img[1, yy, xx], img[2, yy, xx])
                if c is not None:
                    counts[c] += 1
    else:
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
    print('>>>  session=%d' % session)

def send_ring(event_id, color, uart):
    """$RING,<session>,<event_id>,<color>\\n"""
    if not SESSION:
        return
    try:
        uart.write(('$RING,%d,%d,%s\n' % (SESSION, event_id & 65535, color)).encode())
    except Exception:
        pass

def update_ring_detector(detected, now_ms, uart):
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
    if ring_latched and detected == ring_latched_color:
        if time.ticks_diff(now_ms, ring_last_tx_ms) >= RING_RESEND_MS:
            send_ring(ring_event_id, ring_latched_color, uart)
            ring_last_tx_ms = now_ms
        return False
    if ring_candidate != detected:
        ring_candidate = detected
        ring_candidate_ms = now_ms
        ring_latched = False
        return False
    if time.ticks_diff(now_ms, ring_candidate_ms) < RING_STABLE_MS:
        return False
    if ring_latched:
        return False
    ring_event_id = ring_event_id + 1 & 65535
    ring_latched = True
    ring_latched_color = detected
    ring_last_tx_ms = now_ms
    send_ring(ring_event_id, detected, uart)
    print('>>>  #%d =%s' % (ring_event_id, detected))
    return True

def get_img_info(img):
    shape = img.shape
    if len(shape) == 3 and shape[0] == 3:
        cam_h = shape[1]
        cam_w = shape[2]
        layout = 0
        return (cam_w, cam_h, layout)
    if len(shape) == 3 and shape[2] == 3:
        cam_h = shape[0]
        cam_w = shape[1]
        layout = 1
        return (cam_w, cam_h, layout)
    return (rgb888p_size[0], rgb888p_size[1], 0)

def scale_roi(roi, sx, sy):
    x, y, w, h = roi
    return (int(x * sx), int(y * sy), int(w * sx), int(h * sy))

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
    return (x, y, w, h)

def get_vertical_line_position_from_gray(img, roi, layout):
    x, y, w, h = roi
    scan_ys = [y + h * 2 // 3, y + h * 3 // 4, y + h * 7 // 8]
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
                gray = r + (g << 1) + b >> 2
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
                center_x = best_start + best_count * SCAN_X_STEP // 2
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
                gray = r + (g << 1) + b >> 2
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
                center_x = best_start + best_count * SCAN_X_STEP // 2
                center_sum += center_x * best_count
                weight_sum += best_count
    if weight_sum <= 0:
        return None
    return center_sum // weight_sum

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
                gray = r + (g << 1) + b >> 2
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
    line_x = get_vertical_line_position_from_gray(img, line_roi, layout)
    global _last_line_x, _reacquire_count, _reacquire_candidate, _coast_frames
    if line_x is None:
        _reacquire_count = 0
        _reacquire_candidate = None
        _coast_frames += 1
        if _last_line_x is not None and _coast_frames <= LINE_COAST_MAX_FRAMES:
            line_x = _last_line_x
        else:
            line_x = None
            _last_line_x = None
    else:
        _coast_frames = 0
        if _last_line_x is not None and abs(line_x - _last_line_x) <= MAX_LINE_JUMP_PX:
            _last_line_x = line_x
            _reacquire_count = 0
            _reacquire_candidate = None
        else:
            if _reacquire_candidate is not None and abs(line_x - _reacquire_candidate) <= MAX_LINE_JUMP_PX // 2:
                _reacquire_count += 1
            else:
                _reacquire_count = 1
            _reacquire_candidate = line_x
            if _reacquire_count >= LINE_REACQUIRE_FRAMES:
                _last_line_x = line_x
                _reacquire_count = 0
                _reacquire_candidate = None
            else:
                line_x = _last_line_x
    place = 1 if line_x is None else 0
    error = None if line_x is None else int((line_x - CALIB_CENTER_BASE * sx) / sx)
    return {'line_x': line_x, 'error': error, 'place': place}

class App(BaseApp):

    def __init__(self, app_manager):
        try:
            with open('/sdcard/apps/line_follow/icon.png', 'rb') as f:
                bg_image_cache = f.read()
                img_bg = lv.img_dsc_t({'data_size': len(bg_image_cache), 'data': bg_image_cache})
        except Exception:
            img_bg = None
        self.app_manager = app_manager
        self.config = app_manager.config
        self.text_config = app_manager.text_config
        super().__init__(app_manager, name='', icon=img_bg)
        self.uart = getattr(app_manager, 'uart', None)
        self.pl = app_manager.pl

    def initialize(self):
        self._on_start(None)

    def _on_start(self, evt):
        try:
            proto = Proto()
            run_refcar(self.pl, self.uart, proto)
        except Exception as e:
            log = 'line_follow CRASH: %r\n' % e
            print('!!!', log)
            try:
                sys.print_exception(e, sys.stdout)
            except Exception:
                pass
            try:
                with open('/sdcard/error_log.txt', 'w') as f:
                    f.write(log)
            except Exception:
                pass
            try:
                self.model_dialog.show(title='', content=str(e), icon_symbol=lv.SYMBOL.WARNING, btn_texts=[''], width=480, height=300)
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

def run_refcar(pl, uart, proto):
    """Line camera: stream raw pixel error; F407 owns the steering PID.

    Repeated RUN commands are harmless. Text STOP does not freeze perception.
    Binary CTRL still supports explicit telemetry pause/resume for bench use.
    """
    rx_text = ''
    running = paused = False
    clock = time.clock()
    cam_w, cam_h = rgb888p_size
    layout = 0
    image_info_ready = False
    last_send = time.ticks_ms()
    while True:
        os.exitpoint()
        try:
            data = uart.read()
        except Exception:
            data = None
        if data:
            rx_text += data.decode('utf-8', 'ignore')
            while '\n' in rx_text:
                command, rx_text = rx_text.split('\n', 1)
                command = command.strip()
                if command == '$RUN' or command.startswith('$RUN,'):
                    try:
                        sid = int(command.split(',')[1]) if ',' in command else 0
                    except ValueError:
                        continue
                    if not 0 <= sid <= 4294967295:
                        continue
                    if sid != SESSION:
                        reset_ring_session(sid)
                    running = True
            if len(rx_text) > 96:
                rx_text = ''
            for command, payload in proto.feed(data):
                if command == 32 and payload:
                    if payload[0] == 1:
                        paused = True
                    elif payload[0] == 2:
                        paused = False
                elif command == 63:
                    stamp = struct.unpack('<H', payload[:2])[0] if len(payload) >= 2 else 0
                    uart.write(proto.pong(stamp, 1))
        if not running:
            time.sleep_ms(5)
            continue
        if not HEADLESS and tp is not None:
            touches = tp.read(1)
            if touches and touches[0].event == TOUCH.EVENT_DOWN and (touches[0].x < 100) and (touches[0].y < 100):
                return
        clock.tick()
        img = pl.get_frame()
        if not image_info_ready:
            cam_w, cam_h, layout = get_img_info(img)
            image_info_ready = True
        update_threshold(img, layout)
        state = get_line_state(img, cam_w, cam_h, layout)
        raw_error = state['error']
        error_px = 0 if raw_error is None else max(-ERROR_PX_MAX, min(ERROR_PX_MAX, int(raw_error)))
        flags = 2 if state['place'] else 0
        now = time.ticks_ms()
        if SESSION:
            update_ring_detector(detect_ring_color(img, cam_w, cam_h, layout), now, uart)
        if DEBUG_LOG_ENABLE:
            debug_log(now, state['line_x'], error_px, flags, BLACK_GRAY_THRESHOLD)
        pl.show_image()
        if not paused and time.ticks_diff(now, last_send) >= UART_SEND_INTERVAL_MS:
            try:
                uart.write(proto.error(error_px, flags))
            except Exception:
                pass
            last_send = now
