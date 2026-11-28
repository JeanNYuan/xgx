# -*- coding: utf-8 -*-
# ============================================================
# 寻线循迹 独立自启动版 v8（工创赛 · 教室环形赛道）
# ============================================================
# 【v8 = 精简重构】脱离亚博 launcher 系统，SD 卡只需本文件 + boot.py：
#   - 开机自启：CanMV 上电自动执行 /sdcard/main.py，直接进循迹主循环
#   - 不再依赖 ybMain(BaseApp) / ybUtils / libs / configs / res / resources
#   - lvgl 界面层整体移除：OSD 用 image.Image(ARGB8888) 原生画布（固件内置）
#   - UART2 自行初始化（FPIOA 引脚11=TXD 12=RXD，115200）
#   - 崩溃自动恢复：异常写 /sdcard/error_log.txt，8 秒后 machine.reset() 重启
# 【算法 = v7.1 全量保留】逐条带扫描 + 实测边缘包裹（黄/青线）；
#   横杠行宽 >1.6×线宽EMA 不更新中心；断线重找种子；先 mean_pool 再灰度化；
#   Otsu 每 8 帧；OSD 每 2 帧；中值滤波 + 突变拒绝 + 矢量 EMA
# 【串口协议 v1.0 二进制】AA 55|LEN|CMD|SEQ|PAYLOAD|CRC8(poly 0x07) 小端
#   0x21 VECTOR 每帧发（~20fps≥10Hz）；0x2F PONG 应答 PING；
#   0x23 LINE_ERR 丢线>500ms；接收 0x20 CTRL(1暂停/2恢复/3重载标定) 非阻塞
# ============================================================
import os, sys, gc, time, math, struct
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *
from libs.PipeLine import PipeLine
import image

# ---------------- 算法参数（320x240 算法坐标系） ----------------
GRAY_THRESH = 60        # Otsu 失败兜底
TRACK_WIN = 70          # 跟踪窗口半宽
RATE = 20               # 每条带最大横向移动
W_MIN, W_MAX = 8, 80    # 种子/线段宽度范围
W_TARGET0 = 28.0        # 初始线宽基准（EMA 自动学习）
BAR_RATIO = 1.8         # 宽度 > 1.8×线宽EMA = 横杠（完整横杠，记 bars）
BAND_H = 20             # 条带高度
Y_TOP = 96              # 跟踪最高行
JUMP_TH = 45.0          # err 突变拒绝阈值
CROSS_STABLE = 2        # 十字连续帧确认
CENTER_X = 160.0
CENTER_TOL_PX = 6.0
VERTICAL_ANGLE_TOL = 8.0
ANGLE_REF = 90.0
CURVE_ANGLE_TH = 25.0
LOST_MAX_FRAMES = 10
UART_ID, UART_BAUD = 2, 115200
DEBUG_ASCII = False     # True=把帧内容打印到 REPL（不进串口流）
LOST_ERR_MS = 500       # 连续丢线超时 → LINE_ERR code=1
BOOT_ERR_RESET_MS = 8000  # 启动/运行崩溃后自动重启延时
# ----------------------------------------------------------------


def crc8(data):
    """CRC8: poly=0x07 init=0x00 不反转，覆盖 LEN~PAYLOAD"""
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
    """串口二进制协议 v1.0：组帧(发送) + 字节流状态机(接收)"""

    def __init__(self):
        self.seq = 0
        self.rx_state = 0        # 0找AA 1找55 2读LEN 3收负载+CRC
        self.rx_len = 0
        self.rx_buf = bytearray()

    def _frame(self, cmd, payload=b""):
        self.seq = (self.seq + 1) & 0xFF
        body = bytes([len(payload), cmd, self.seq]) + payload
        return b"\xAA\x55" + body + bytes([crc8(body)])

    def vector(self, vx, vy, conf, ts):
        vxi = int(round(vx * 100.0))
        vyi = int(round(vy * 100.0))
        vxi = min(100, max(-100, vxi))
        vyi = min(100, max(-100, vyi))
        return self._frame(0x21, struct.pack("<hhBBH", vxi, vyi, conf, 0, ts))

    def pong(self, ts, state):
        return self._frame(0x2F, struct.pack("<HB", ts, state))

    def line_err(self, code):
        return self._frame(0x23, bytes([code]))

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
                if b > 32:
                    self.rx_state = 0
                else:
                    self.rx_len = b
                    self.rx_buf = bytearray()
                    self.rx_state = 3
            elif self.rx_state == 3:
                self.rx_buf.append(b)
                # CMD(1)+SEQ(1)+PAYLOAD(len)+CRC(1) = len+3
                if len(self.rx_buf) >= self.rx_len + 3:
                    self.rx_state = 0
                    cmd = self.rx_buf[0]
                    seq = self.rx_buf[1]
                    payload = bytes(self.rx_buf[2:2 + self.rx_len])
                    crc = self.rx_buf[2 + self.rx_len]
                    if crc == crc8(bytes([self.rx_len, cmd, seq]) + payload):
                        out.append((cmd, payload))
        return out


def angle_diff(a, b):
    d = abs(a - b) % 180.0
    return d if d <= 90.0 else 180.0 - d


class LineFollow:
    def __init__(self, pl, uart):
        self.pl = pl
        self.uart = uart
        self.auto_thr = None
        self.thr_cnt = 0
        self.frame_cnt = 0
        self.checked = False
        self.w_ema = W_TARGET0
        self.hist_err = []
        self.last_err = None
        self.vx_s, self.vy_s = 0.0, -1.0
        self.cross_cnt = 0
        self.pts = []
        self.bars = []
        self.fps = 0.0
        self.proto = Proto()
        self.paused = False
        self.start_ms = time.ticks_ms()
        self.lost_t0 = None
        self.lost_err_sent = False
        self.pong_state = 1
        self.osd_cnt = 0
        self.ms_snap = self.ms_prep = self.ms_track = self.ms_osd = 0

    def _uart_write(self, data):
        try:
            if self.uart is not None and data:
                self.uart.write(data)
        except Exception:
            pass

    def send_vector(self, vx, vy, conf):
        self._uart_write(self.proto.vector(vx, vy, conf, time.ticks_ms() & 0xFFFF))
        if DEBUG_ASCII:
            print("TX VECTOR vx=%.2f vy=%.2f conf=%d" % (vx, vy, conf))

    def send_pong(self, state):
        self._uart_write(self.proto.pong(time.ticks_ms() & 0xFFFF, state))

    def send_line_err(self, code):
        self._uart_write(self.proto.line_err(code))
        print("LINE_ERR code=%d" % code)

    def handle_rx(self):
        if self.uart is None:
            return
        try:
            rx = self.uart.read()
        except Exception:
            return
        if not rx:
            return
        for cmd, payload in self.proto.feed(rx):
            if cmd == 0x3F:
                if self.paused:
                    self.pong_state = 4
                elif time.ticks_diff(time.ticks_ms(), self.start_ms) < 1000:
                    self.pong_state = 0
                else:
                    self.pong_state = 1
                self.send_pong(self.pong_state)
            elif cmd == 0x20 and len(payload) >= 1:
                action = payload[0]
                if action == 1:
                    self.paused = True
                    print("CTRL pause")
                elif action == 2:
                    self.paused = False
                    print("CTRL resume")
                elif action == 3:
                    self.auto_thr = None
                    self.thr_cnt = 0
                    self.w_ema = W_TARGET0
                    self.hist_err = []
                    self.last_err = None
                    print("CTRL reload calib")

    # ---- Otsu 自适应阈值（EMA 平滑，必须 int） ----
    def get_adaptive_thr(self, gray):
        self.thr_cnt += 1
        if self.auto_thr is not None and self.thr_cnt % 8 != 0:
            return self.auto_thr
        try:
            hist = gray.get_histogram(roi=(40, 60, 240, 150))
            thr = int(hist.get_threshold())
            if self.auto_thr is None:
                self.auto_thr = thr
            else:
                self.auto_thr = int(0.7 * self.auto_thr + 0.3 * thr)
            return self.auto_thr
        except Exception:
            return GRAY_THRESH if self.auto_thr is None else self.auto_thr

    # ---- 逐条带扫描跟踪（实测边缘包裹） ----
    def track_line(self, gray, thr):
        pts, bars = [], []
        bar_th = max(60.0, self.w_ema * BAR_RATIO)
        win = int(min(TRACK_WIN, self.w_ema * 1.5 + 8))

        blobs = gray.find_blobs([(0, thr)], roi=(0, 215, 320, 25),
                                merge=False, area_threshold=40)
        px = pxl = pxr = None
        best_s = 1e9
        for b in blobs:
            w = b.w()
            if W_MIN <= w <= W_MAX:
                s = abs(b.cx() - CENTER_X) + 2.0 * abs(w - self.w_ema)
                if s < best_s:
                    best_s = s
                    px, pxl, pxr = b.cx(), b.x(), b.x() + w - 1
        y_start = 225
        if px is None:
            # 断线重找：线没伸到画面底部时向上搜
            for ys in range(215, 130, -BAND_H):
                blobs = gray.find_blobs([(0, thr)], roi=(0, ys - BAND_H, 320, BAND_H),
                                        merge=False, area_threshold=40)
                for b in blobs:
                    w = b.w()
                    if W_MIN <= w <= W_MAX:
                        s = abs(b.cx() - CENTER_X) + 2.0 * abs(w - self.w_ema)
                        if s < best_s:
                            best_s = s
                            px, pxl, pxr = b.cx(), b.x(), b.x() + w - 1
                            y_start = ys
                if px is not None:
                    break
        if px is None:
            return None, bars

        lost = 0
        y = y_start
        while y >= Y_TOP:
            xa = int(max(0, px - win))
            w_win = int(min(320 - xa, win * 2))
            blobs = gray.find_blobs([(0, thr)], roi=(xa, y - BAND_H, w_win, BAND_H),
                                    merge=False, area_threshold=30)
            best, best_score = None, 1e9
            for b in blobs:
                bx, bw = b.x(), b.w()
                if bx + bw < pxl - 4 or bx > pxr + 4:
                    continue
                score = abs(b.cx() - px) + abs(bw - self.w_ema)
                if score < best_score:
                    best, best_score = b, score
            if best is None or best_score > win:
                lost += 1
                if lost >= 4:
                    break
                pts.append((px, y, 0, pxl, pxr))
                y -= BAND_H
                continue
            lost = 0
            w_total = best.w()
            if w_total > self.w_ema * 1.6:
                # 横杠/拐角行：>1.6×线宽一律不更新中心/边缘（抗十字关键）
                pts.append((px, y, w_total, pxl, pxr))
                if w_total > bar_th:
                    bars.append((y, w_total))
            else:
                px = min(max(best.cx(), px - RATE), px + RATE)
                pxl = min(max(best.x(), pxl - RATE), pxl + RATE)
                pxr = min(max(best.x() + best.w() - 1, pxr - RATE), pxr + RATE)
                pts.append((px, y, w_total, pxl, pxr))
                self.w_ema = 0.7 * self.w_ema + 0.3 * w_total
            y -= BAND_H

        if len(pts) < 4:
            return None, bars
        if len(pts) >= 5:
            xs = [p[0] for p in pts]
            ls = [p[3] for p in pts]
            rs = [p[4] for p in pts]
            med = [xs[:], ls[:], rs[:]]
            for i in range(2, len(xs) - 2):
                med[0][i] = sorted(xs[i - 2:i + 3])[2]
                med[1][i] = sorted(ls[i - 2:i + 3])[2]
                med[2][i] = sorted(rs[i - 2:i + 3])[2]
            pts = [(med[0][i], pts[i][1], pts[i][2], med[1][i], med[2][i])
                   for i in range(len(pts))]
        return pts, bars

    def fit_segment(self, pts, y_from, y_to):
        seg = [(p[0], p[1]) for p in pts if y_to <= p[1] <= y_from]
        if len(seg) < 3:
            return None
        n = len(seg)
        sy = sum(p[1] for p in seg)
        sx = sum(p[0] for p in seg)
        syy = sum(p[1] * p[1] for p in seg)
        sxy = sum(p[1] * p[0] for p in seg)
        den = n * syy - sy * sy
        if den == 0:
            return None
        k = (n * sxy - sy * sx) / den
        b = (sx - k * sy) / n
        if k == 0:
            return None
        ang = math.degrees(math.atan(1.0 / k)) % 180.0
        y_mid = (y_from + y_to) / 2
        return k * y_mid + b, y_mid, ang

    def temporal(self, err, vx, vy):
        unstable = False
        if self.last_err is not None and abs(err - self.last_err) > JUMP_TH:
            unstable = True
            err = self.last_err
        self.hist_err.append(err)
        if len(self.hist_err) > 5:
            self.hist_err.pop(0)
        err = sorted(self.hist_err)[len(self.hist_err) // 2]
        self.last_err = err
        if not unstable:
            self.vx_s = 0.5 * self.vx_s + 0.5 * vx
            self.vy_s = 0.5 * self.vy_s + 0.5 * vy
            n = math.sqrt(self.vx_s ** 2 + self.vy_s ** 2) or 1.0
            vx, vy = self.vx_s / n, self.vy_s / n
        return err, vx, vy, unstable

    def steering_vector(self, top_pt):
        vx, vy = top_pt[0] - CENTER_X, top_pt[1] - 240
        n = math.sqrt(vx * vx + vy * vy) or 1.0
        vx, vy = vx / n, vy / n
        return vx, vy, math.degrees(math.atan2(vx, -vy))

    # ---- 主循环 ----
    def exce_demo(self):
        prev_angle = ANGLE_REF
        lost_cnt = 0
        clock = time.clock()
        osd = image.Image(640, 480, image.ARGB8888)

        while True:
            os.exitpoint()
            clock.tick()
            _t0 = time.ticks_ms()
            img = self.pl.sensor.snapshot(chn=CAM_CHN_ID_1)
            _t1 = time.ticks_ms()
            # 先 mean_pool 再灰度化（省一大截）；返回值必须接住！
            gray_s = img.mean_pool(2, 2)
            gray_s = gray_s.to_grayscale(copy=True)
            gray_s.gaussian(1)
            _t2 = time.ticks_ms()
            k = 2.0
            thr = self.get_adaptive_thr(gray_s)
            pts, bars = self.track_line(gray_s, thr)
            _t3 = time.ticks_ms()
            self.ms_snap, self.ms_prep, self.ms_track = \
                time.ticks_diff(_t1, _t0), time.ticks_diff(_t2, _t1), time.ticks_diff(_t3, _t2)
            self.frame_cnt += 1
            if not self.checked:
                self.checked = True
                try:
                    print("CHK size=%dx%d thr=%d pts=%d bars=%d (expect 320x240)"
                          % (gray_s.width(), gray_s.height(), thr,
                             len(pts) if pts else 0, len(bars)))
                except Exception:
                    pass
            self.pts = pts if pts else []
            self.bars = bars
            unstable = False

            if pts is None:
                lost_cnt += 1
                state = 99 if lost_cnt >= LOST_MAX_FRAMES else 98
                err, angle = 0.0, prev_angle
                centered = False
                vx, vy, hdg = 0.0, -1.0, 0.0
            else:
                lost_cnt = 0
                y_mid = (pts[-1][1] + pts[0][1]) / 2
                near = self.fit_segment(pts, 240, y_mid)
                far = self.fit_segment(pts, y_mid, Y_TOP)
                angle = near[2] if near else (far[2] if far else 90.0)
                angle_state = far[2] if far else angle
                d = angle_diff(angle_state, ANGLE_REF)
                state = 0 if d <= CURVE_ANGLE_TH else (2 if angle_state > ANGLE_REF else 1)
                err = (near[0] - CENTER_X) if near else (pts[0][0] - CENTER_X)
                tol = CENTER_TOL_PX * (2.5 if state in (1, 2) else 1.0)
                vtol = VERTICAL_ANGLE_TOL * (2.0 if state in (1, 2) else 1.0)
                centered = (state == 0 and angle_diff(angle, ANGLE_REF) <= vtol
                            and abs(err) <= tol)
                prev_angle = angle
                vx, vy, hdg = self.steering_vector(pts[-1])
                err, vx, vy, unstable = self.temporal(err, vx, vy)
                hdg = math.degrees(math.atan2(vx, -vy))

            is_cross = len(bars) >= 5
            self.cross_cnt = self.cross_cnt + 1 if is_cross else 0
            if self.cross_cnt >= CROSS_STABLE and state != 99:
                state = 3

            # 协议收发：VECTOR 每帧发，PING/PONG/CTRL 非阻塞收
            self.handle_rx()
            if not self.paused:
                if state >= 98:
                    if self.lost_t0 is None:
                        self.lost_t0 = time.ticks_ms()
                        self.lost_err_sent = False
                    if (not self.lost_err_sent and time.ticks_diff(
                            time.ticks_ms(), self.lost_t0) > LOST_ERR_MS):
                        self.lost_err_sent = True
                        self.send_line_err(1)
                    self.send_vector(0.0, 0.0, 0)
                else:
                    self.lost_t0 = None
                    self.lost_err_sent = False
                    conf = 150 if unstable else 255
                    self.send_vector(vx, vy, conf)
            self.fps = clock.fps()
            if self.frame_cnt % 10 == 0 or unstable or state >= 98:
                print("fps:%.1f err:%.1f ang:%.1f st:%d hdg:%.1f thr:%d w:%.0f %s "
                      "T:%d/%d/%d/%d"
                      % (self.fps, err, angle, state, hdg, thr, self.w_ema,
                         "U" if unstable else "",
                         self.ms_snap, self.ms_prep, self.ms_track, self.ms_osd))

            # ---- OSD（每 2 帧绘制一次） ----
            self.osd_cnt += 1
            _t4 = time.ticks_ms()
            if self.osd_cnt % 2 == 0:
                osd.clear()
                if self.pts:
                    left_ln = [(p[3] * k, p[1] * k) for p in self.pts]
                    right_ln = [(p[4] * k, p[1] * k) for p in self.pts]
                    for i in range(len(left_ln) - 1):
                        osd.draw_line(int(left_ln[i][0]), int(left_ln[i][1]),
                                      int(left_ln[i + 1][0]), int(left_ln[i + 1][1]),
                                      color=(0, 255, 255), thickness=3)
                        osd.draw_line(int(right_ln[i][0]), int(right_ln[i][1]),
                                      int(right_ln[i + 1][0]), int(right_ln[i + 1][1]),
                                      color=(255, 255, 0), thickness=3)
                p6 = [(p[0] * k, p[1] * k) for p in self.pts]
                for i in range(len(p6) - 1):
                    osd.draw_line(int(p6[i][0]), int(p6[i][1]),
                                  int(p6[i + 1][0]), int(p6[i + 1][1]),
                                  color=(0, 230, 0), thickness=4)
                for by, bw in bars:
                    bx = self.pts[0][0] if self.pts else CENTER_X
                    osd.draw_line(int((bx - 90) * k), int(by * k),
                                  int((bx + 90) * k), int(by * k),
                                  color=(255, 0, 255), thickness=4)
                if self.pts:
                    y_mid = (self.pts[-1][1] + self.pts[0][1]) / 2
                    near = self.fit_segment(self.pts, 240, y_mid)
                    if near:
                        a = math.radians(near[2])
                        dx, dy = 130 * math.cos(a), 130 * math.sin(a)
                        osd.draw_line(int(near[0] * k - dx), int(near[1] * k - dy),
                                      int(near[0] * k + dx), int(near[1] * k + dy),
                                      color=(255, 0, 0), thickness=5)
                osd.draw_line(int(CENTER_X * k), 0, int(CENTER_X * k), 480,
                              color=(0, 255, 255), thickness=2)
                osd.draw_arrow(int(CENTER_X * k), 478,
                               int((CENTER_X + vx * 90) * k), int((239 + vy * 90) * k),
                               color=(255, 0, 0), thickness=5)
                st_name = {0: "STRAIGHT", 1: "LEFT", 2: "RIGHT",
                           3: "CROSS!STOP", 98: "HOLD", 99: "LOST"}[state]
                osd.draw_string_advanced(8, 8, 32,
                                         "err:%.0f st:%s" % (err, st_name),
                                         color=(255, 255, 255))
                osd.draw_string_advanced(8, 48, 32,
                                         "hdg:%.0f thr:%d fps:%.0f"
                                         % (hdg, thr, self.fps),
                                         color=(255, 220, 120))
                if centered:
                    osd.draw_string_advanced(8, 88, 32, "CENTERED",
                                             color=(0, 255, 0))
                if unstable:
                    osd.draw_string_advanced(8, 128, 32, "JUMP",
                                             color=(255, 0, 0))
                Display.show_image(osd, 0, 0, Display.LAYER_OSD3)
                self.ms_osd = time.ticks_diff(time.ticks_ms(), _t4)


# ---------------- 启动引导 ----------------

def _stage(text):
    """阶段指示：每步初始化前先上屏，硬挂时屏幕停在最后一句=崩溃位置"""
    try:
        img = image.Image(640, 480, image.ARGB8888)
        img.clear()
        img.draw_string_advanced(20, 220, 32, "BOOT: " + text, color=(0, 255, 255))
        Display.show_image(img, 0, 0, Display.LAYER_OSD3)
    except Exception:
        pass


def init_camera_display():
    """v9：照参考项目（已验证自启动可跑）用 PipeLine 封装初始化。
    PipeLine.create 内部：nn.shrink 之后 sensor 三通道配置 + Display.init +
    MediaManager.init + sensor.run，与 launcher 环境完全同构。"""
    pl = PipeLine(rgb888p_size=[224, 224], display_size=[640, 480],
                  display_mode="lcd", osd_layer_num=1)
    pl.create()
    return pl


def init_uart():
    """UART2：引脚 11=TXD 12=RXD（与 DAPLink 接线一致）"""
    try:
        fpioa = FPIOA()
        fpioa.set_function(11, FPIOA.UART2_TXD)
        fpioa.set_function(12, FPIOA.UART2_RXD)
        return UART(UART_ID, UART_BAUD)
    except Exception as e:
        print("uart init failed:", repr(e))
        return None


def boot():
    # ★ K230 固件内存：nncase 预留 AI 内存必须 shrink（PipeLine.create 内部也会做）
    try:
        import nncase_runtime as nn
        nn.shrink_memory_pool()
    except Exception as e:
        print("nn shrink skip:", repr(e))
    _stage("init camera")
    pl = init_camera_display()
    _stage("init uart")
    uart = init_uart()
    _stage("line follow start")
    demo = LineFollow(pl, uart)
    demo.exce_demo()          # 正常永不返回


while True:
    try:
        boot()
    except Exception as e:
        # 崩溃恢复：写日志 → 屏幕提示 → 自动重启（比赛无人值守）
        try:
            # 屏幕直接显示异常文本（不依赖电脑/日志文件，bootloop 时一眼定位）
            msg = repr(e)[:300]
            sys.print_exception(e, sys.stdout)
            try:
                with open("/sdcard/error_log.txt", "w") as f:
                    sys.print_exception(e, f)
            except Exception:
                pass
            img = image.Image(640, 480, image.ARGB8888)
            img.clear()
            img.draw_string_advanced(20, 20, 32, "BOOT ERROR, restart in 8s",
                                     color=(255, 0, 0))
            for i in range(0, len(msg), 38):     # 每 38 字符一行，最多 8 行
                img.draw_string_advanced(20, 80 + (i // 38) * 40, 24,
                                         msg[i:i + 38], color=(255, 255, 255))
            Display.show_image(img, 0, 0, Display.LAYER_OSD3)
        except Exception:
            pass
        gc.collect()
        time.sleep_ms(BOOT_ERR_RESET_MS)
        import machine
        machine.reset()
