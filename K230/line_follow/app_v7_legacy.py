# -*- coding: utf-8 -*-
# ============================================================
# 寻线循迹 App v7.1（工创赛 · 教室环形赛道）
# 算法 = 电脑版 real_test.py v4：逐条带扫描 + 实测边缘包裹
# 【v7.1 改动】
#   性能：OSD 每 2 帧绘制一次（640x480 ARGB8888 clear+show 是大头）；
#         Otsu 直方图每 8 帧；主循环分段计时每 10 帧打印，用于定位瓶颈
#   抗十字：宽度门限收紧——行宽 > 1.6×线宽EMA 一律不更新中心/边缘
#         （旧版 >1.8× 才跳过，十字拐角行宽 1.6~1.8× 会把中心拉向横杠）
# 【v7 改动】二进制协议 v1.0（VECTOR 每帧发/PING→PONG/CTRL/LINE_ERR）
# 【串口协议 v1.0 二进制版】（替换旧 ASCII $ 帧）
#   帧格式 AA 55 | LEN | CMD | SEQ | PAYLOAD | CRC8，小端
#   CRC8: 多项式0x07 初值0x00 不反转，覆盖 LEN~PAYLOAD
#   发送：
#     0x21 VECTOR  LEN=8  vx i16 / vy i16 / conf u8 / rsv u8 / ts u16
#          每帧循环发送(~20fps，≥10Hz 达标)；vx/vy=归一矢量×100，
#          丢线时 conf=0 且 vx=vy=0
#     0x2F PONG    LEN=3  ts u16 / state u8（收到 0x3F PING 立即回）
#     0x23 LINE_ERR LEN=1 code=1 连续丢线>500ms（每次丢线episode只发一次）
#   接收（非阻塞，主循环每帧 uart.read() 喂解析器）：
#     0x20 CTRL    LEN=1  1=暂停输出 2=恢复 3=重载标定(重置Otsu/线宽EMA)
#   PONG state：0=启动中(上电1s内) 1=循迹中 4=空闲(暂停) 5=故障
#   调试开关 DEBUG_ASCII=True 时把帧内容打到 REPL（不打进串口流，
#   避免污染二进制协议）
# 【算法 = v6 沿用】先 mean_pool 再灰度化；实测边缘包裹(黄/青线)；
#   横杠行不更新中心；断线重找种子；Otsu 降频；OSD 精简
# ============================================================
import lvgl as lv
import os, sys, gc, time, math, _thread, struct
from ybMain.base_app import BaseApp
from media.sensor import *
from media.display import *
from media.media import *
from machine import TOUCH
import image

# ---------------- 算法参数（320x240 算法坐标系） ----------------
GRAY_THRESH = 60        # Otsu 失败兜底
TRACK_WIN = 70          # 跟踪窗口半宽
RATE = 20               # 每条带最大横向移动
W_MIN, W_MAX = 8, 80    # 种子/线段宽度范围（放宽适配粗线）
W_TARGET0 = 28.0        # 初始线宽基准（EMA 自动学习修正）
BAR_RATIO = 1.8         # 宽度 > 1.8×线宽EMA = 横杠
BAND_H = 20             # 条带高度（条带数≈7，减少 find_blobs 调用提帧率）
Y_TOP = 96              # 跟踪最高行
JUMP_TH = 45.0          # err 突变拒绝阈值
CROSS_STABLE = 2        # 十字连续帧确认
CENTER_X = 160.0
CENTER_TOL_PX = 6.0
VERTICAL_ANGLE_TOL = 8.0
ANGLE_REF = 90.0
CURVE_ANGLE_TH = 25.0
LOST_MAX_FRAMES = 10
UART_BAUD = 115200
DEBUG_ASCII = False    # True=把帧内容打印到 REPL 调试（不进串口流）
LOST_ERR_MS = 500      # 连续丢线超时 → 上报 LINE_ERR code=1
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

    # ---- 发送 ----
    def _frame(self, cmd, payload=b""):
        self.seq = (self.seq + 1) & 0xFF
        body = bytes([len(payload), cmd, self.seq]) + payload
        return b"\xAA\x55" + body + bytes([crc8(body)])

    def vector(self, vx, vy, conf, ts):
        """0x21 VECTOR: vx/vy i16[-100,100], conf u8, rsv u8, ts u16"""
        vxi = int(round(vx * 100.0))
        vyi = int(round(vy * 100.0))
        vxi = min(100, max(-100, vxi))
        vyi = min(100, max(-100, vyi))
        return self._frame(0x21, struct.pack("<hhBBH", vxi, vyi, conf, 0, ts))

    def pong(self, ts, state):
        """0x2F PONG: ts u16, state u8"""
        return self._frame(0x2F, struct.pack("<HB", ts, state))

    def line_err(self, code):
        """0x23 LINE_ERR: code u8"""
        return self._frame(0x23, bytes([code]))

    # ---- 接收（非阻塞字节流喂入，返回 [(cmd, payload), ...]） ----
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
                if b > 32:               # LEN 越界：丢弃帧，从下一字节重搜头
                    self.rx_state = 0
                else:
                    self.rx_len = b
                    self.rx_buf = bytearray()
                    self.rx_state = 3
            elif self.rx_state == 3:
                self.rx_buf.append(b)
                # 需收满 CMD(1)+SEQ(1)+PAYLOAD(len)+CRC(1) = len+3 字节
                if len(self.rx_buf) >= self.rx_len + 3:
                    self.rx_state = 0
                    cmd = self.rx_buf[0]
                    seq = self.rx_buf[1]
                    payload = bytes(self.rx_buf[2:2 + self.rx_len])
                    crc = self.rx_buf[2 + self.rx_len]
                    if crc == crc8(bytes([self.rx_len, cmd, seq]) + payload):
                        out.append((cmd, payload))
                    # CRC 失败：从下一字节继续搜同步头（状态已归 0）
        return out

tp = TOUCH(0)
os.exitpoint(os.EXITPOINT_ENABLE)


def angle_diff(a, b):
    d = abs(a - b) % 180.0
    return d if d <= 90.0 else 180.0 - d


class LineFollowDemo:
    def __init__(self, pl, uart=None):
        self.pl = pl
        self.uart = uart
        self.exited = False
        self.auto_thr = None
        self.thr_cnt = 0                # Otsu 降频计数
        self.frame_cnt = 0              # 打印降频计数
        self.checked = False            # 首帧预处理自检（打印尺寸/阈值/种子）
        self.w_ema = W_TARGET0          # 线宽在线学习（EMA）
        self.hist_err = []
        self.last_err = None
        self.vx_s, self.vy_s = 0.0, -1.0
        self.cross_cnt = 0
        self.pts = []                   # 本帧跟踪点列（算法坐标）
        self.bars = []                  # 本帧横杠行
        self.fps = 0.0
        # ---- 协议 v1.0 状态 ----
        self.proto = Proto()
        self.paused = False             # CTRL action=1 暂停循迹输出
        self.start_ms = time.ticks_ms() # PONG state=0 启动中窗口
        self.lost_t0 = None             # 进入 LOST 的时刻（ticks）
        self.lost_err_sent = False      # 本次丢线 episode 是否已上报过
        self.pong_state = 1             # 最近一次 PONG 用的 state
        self.osd_cnt = 0                # OSD 绘制降频计数
        self.ms_snap = self.ms_prep = self.ms_track = self.ms_osd = 0

    def _uart_write(self, data):
        try:
            if self.uart is not None and data:
                self.uart.write(data)
        except Exception:
            pass

    def send_vector(self, vx, vy, conf):
        """0x21 每帧循环发送（~20fps，满足 ≥10Hz）"""
        self._uart_write(self.proto.vector(vx, vy, conf, time.ticks_ms() & 0xFFFF))
        if DEBUG_ASCII:
            print("TX VECTOR vx=%.2f vy=%.2f conf=%d" % (vx, vy, conf))

    def send_pong(self, state):
        self._uart_write(self.proto.pong(time.ticks_ms() & 0xFFFF, state))

    def send_line_err(self, code):
        self._uart_write(self.proto.line_err(code))
        print("LINE_ERR code=%d" % code)

    def handle_rx(self):
        """非阻塞收：主循环每帧调一次；CTRL 命令即时生效"""
        if self.uart is None:
            return
        try:
            rx = self.uart.read()
        except Exception:
            return
        if not rx:
            return
        for cmd, payload in self.proto.feed(rx):
            if cmd == 0x3F and self.uart is not None:
                # PING → 立即 PONG；state: 0启动中 1循迹中 4空闲(暂停)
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
                    # 重载标定：重置 Otsu EMA / 线宽 EMA / 时序滤波
                    self.auto_thr = None
                    self.thr_cnt = 0
                    self.w_ema = W_TARGET0
                    self.hist_err = []
                    self.last_err = None
                    print("CTRL reload calib")

    # ---- Otsu 自适应阈值（EMA 平滑，必须 int） ----
    def get_adaptive_thr(self, gray):
        # 降频：直方图 Otsu 每 8 帧算一次，其余帧沿用平滑值，省算力
        self.thr_cnt += 1
        if self.auto_thr is not None and self.thr_cnt % 8 != 0:
            return self.auto_thr
        try:
            hist = gray.get_histogram(roi=(40, 60, 240, 150))
            thr = int(hist.get_threshold())          # 必须 int，float 会让阈值报错
            if self.auto_thr is None:
                self.auto_thr = thr
            else:
                self.auto_thr = int(0.7 * self.auto_thr + 0.3 * thr)
            return self.auto_thr
        except Exception:
            return GRAY_THRESH if self.auto_thr is None else self.auto_thr

    # ---- 逐条带扫描跟踪（电脑版 v4 同款：实测边缘包裹） ----
    def track_line(self, gray, thr):
        pts, bars = [], []
        bar_th = max(60.0, self.w_ema * BAR_RATIO)   # 横杠阈值随线宽自适应
        # ★ 动态窗口：线两侧只留 0.5×线宽的余量 —— 旁侧细线进不来
        win = int(min(TRACK_WIN, self.w_ema * 1.5 + 8))

        # 底部种子：宽度接近线宽EMA + 离中心近者优先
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
            # ★ 断线重找：线没伸到画面底部（如梯子段半空结束）时向上搜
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
                # ★ 包裹走廊：与上一条带 [pxl,pxr] 无重叠的黑段直接淘汰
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
                # ★ 横杠/十字拐角行：宽度超过线宽1.6倍一律不更新中心/边缘，
                #   只记宽度供十字判定。旧版 >1.8×(bar_th) 才跳过，拐角行
                #   宽度 1.6~1.8× 会把中心拉向横杠 → 绿线在十字处被带歪的元凶
                pts.append((px, y, w_total, pxl, pxr))
                if w_total > bar_th:
                    bars.append((y, w_total))
            else:
                nx = min(max(best.cx(), px - RATE), px + RATE)
                px = nx
                pxl = min(max(best.x(), pxl - RATE), pxl + RATE)
                pxr = min(max(best.x() + best.w() - 1, pxr - RATE), pxr + RATE)
                pts.append((px, y, w_total, pxl, pxr))
                self.w_ema = 0.7 * self.w_ema + 0.3 * w_total   # 在线学习线宽
            y -= BAND_H

        if len(pts) < 4:
            return None, bars
        # 中值滤波去毛刺（中心 + 左右边缘三组）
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
        k = (n * sxy - sy * sx) / den          # x = k*y + b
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
    def exce_demo(self, loading_text="Loading ..."):
        prev_angle = ANGLE_REF
        lost_cnt = 0
        clock = time.clock()
        osd = image.Image(640, 480, image.ARGB8888)

        while True:
            point = tp.read(1)
            if len(point):
                pt = point[0]
                if pt.event == TOUCH.EVENT_DOWN and pt.x < 100 and pt.y < 100:
                    self.exit_demo()
                    break

            os.exitpoint()
            clock.tick()
            _t0 = time.ticks_ms()
            img = self.pl.sensor.snapshot(chn=CAM_CHN_ID_1)
            _t1 = time.ticks_ms()
            # ★ v6 提速核心：先 mean_pool 再灰度化（顺序反过来省一大截）
            #   640x480 RGB565 --mean_pool(2,2)--> 320x240 RGB565
            #                    --to_grayscale(copy=True)--> 320x240 GRAY
            #   灰度转换像素量从 30.7万 降到 7.7万（原 640 全图灰度拷贝是最大开销）；
            #   mean_pool 对彩色图做 2x2 均值本身也起到降噪作用。
            #   铁律：to_grayscale / mean_pool 都【返回新图像对象】，必须接住返回值！
            #   上一版写成 gray_s.to_grayscale(copy=False) 却丢弃返回值导致静默全瞎。
            #   find_blobs([(0,thr)]) 用 Otsu 门限只保留黑线，杂色被排除。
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
                if near:
                    err = near[0] - CENTER_X
                else:
                    err = pts[0][0] - CENTER_X
                tol = CENTER_TOL_PX * (2.5 if state in (1, 2) else 1.0)
                vtol = VERTICAL_ANGLE_TOL * (2.0 if state in (1, 2) else 1.0)
                centered = (state == 0 and angle_diff(angle, ANGLE_REF) <= vtol
                            and abs(err) <= tol)
                prev_angle = angle
                vx, vy, hdg = self.steering_vector(pts[-1])
                err, vx, vy, unstable = self.temporal(err, vx, vy)
                hdg = math.degrees(math.atan2(vx, -vy))

            # 十字：横杠条带 ≥5 且连续 2 帧确认
            is_cross = len(bars) >= 5
            self.cross_cnt = self.cross_cnt + 1 if is_cross else 0
            if self.cross_cnt >= CROSS_STABLE and state != 99:
                state = 3

            # ---- 协议收发（v1.0 二进制：VECTOR 每帧发，PING/PONG/CTRL 非阻塞收） ----
            self.handle_rx()
            if not self.paused:
                if state >= 98:
                    # 丢线(HOLD/LOST)：conf=0 且 vx=vy=0；持续>500ms 上报 LINE_ERR(1)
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
                    # 突变拒绝帧置信度降一档，其余满置信
                    conf = 150 if unstable else 255
                    self.send_vector(vx, vy, conf)
            self.fps = clock.fps()
            # 串口打印降频：每 10 帧一次（异常帧/丢线仍打），串口数据每帧照发
            # T 行 = 分段耗时 ms：snapshot / 预处理 / 跟踪 / OSD，用于定位帧率瓶颈
            if self.frame_cnt % 10 == 0 or unstable or state >= 98:
                print("fps:%.1f err:%.1f ang:%.1f st:%d hdg:%.1f thr:%d w:%.0f %s "
                      "T:%d/%d/%d/%d"
                      % (self.fps, err, angle, state, hdg, thr, self.w_ema,
                         "U" if unstable else "",
                         self.ms_snap, self.ms_prep, self.ms_track, self.ms_osd))

            # ---- 标注（ARGB8888 OSD；★ 每 2 帧绘制一次，640x480 clear+show 是大头） ----
            self.osd_cnt += 1
            _t4 = time.ticks_ms()
            if self.osd_cnt % 2 == 0:
                osd.clear()
                # ★ 实测边缘包裹线：黄=左边缘 青=右边缘（把黑线包住）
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
                # 跟踪折线（亮绿粗4）
                p6 = [(p[0] * k, p[1] * k) for p in self.pts]
                for i in range(len(p6) - 1):
                    osd.draw_line(int(p6[i][0]), int(p6[i][1]),
                                  int(p6[i + 1][0]), int(p6[i + 1][1]),
                                  color=(0, 230, 0), thickness=4)
                # 横杠行（洋红粗条）
                for by, bw in bars:
                    bx = self.pts[0][0] if self.pts else CENTER_X
                    osd.draw_line(int((bx - 90) * k), int(by * k),
                                  int((bx + 90) * k), int(by * k),
                                  color=(255, 0, 255), thickness=4)
                # 近段拟合线（红粗）
                if self.pts:
                    y_mid = (self.pts[-1][1] + self.pts[0][1]) / 2
                    near = self.fit_segment(self.pts, 240, y_mid)
                    if near:
                        a = math.radians(near[2])
                        dx, dy = 130 * math.cos(a), 130 * math.sin(a)
                        osd.draw_line(int(near[0] * k - dx), int(near[1] * k - dy),
                                      int(near[0] * k + dx), int(near[1] * k + dy),
                                      color=(255, 0, 0), thickness=5)
                # 基准中心（青）
                osd.draw_line(int(CENTER_X * k), 0, int(CENTER_X * k), 480,
                              color=(0, 255, 255), thickness=2)
                # 方向矢量箭头（红粗）
                osd.draw_arrow(int(CENTER_X * k), 478,
                               int((CENTER_X + vx * 90) * k), int((239 + vy * 90) * k),
                               color=(255, 0, 0), thickness=5)
                # 文字（32px 大字）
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
                # 退出提示（左上角）
                osd.draw_line(20, 30, 50, 30, color=(255, 255, 255), thickness=4)
                osd.draw_line(20, 30, 35, 15, color=(255, 255, 255), thickness=4)
                osd.draw_line(20, 30, 35, 45, color=(255, 255, 255), thickness=4)
                Display.show_image(osd, 0, 0, Display.LAYER_OSD3)
                self.ms_osd = time.ticks_diff(time.ticks_ms(), _t4)

    def exit_demo(self):
        self.exited = True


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
        super().__init__(app_manager, name="寻线循迹", icon=img_bg)
        self.uart = getattr(app_manager, "uart", None)
        self.pl = app_manager.pl

    def initialize(self):
        _thread.start_new_thread(self._init_ui, ())

    def _init_ui(self):
        try:
            content = lv.obj(self.screen)
            content.set_size(lv.pct(100), lv.pct(100))
            content.set_style_bg_color(lv.color_hex(0xf5f5f5), 0)
            content.set_style_pad_all(20, 0)

            title = lv.label(content)
            title.set_text("K230 寻线循迹（工创赛）")
            title.set_style_text_font(self.app_manager.font_16, 0)
            title.align(lv.ALIGN.TOP_MID, 0, 10)

            desc = lv.label(content)
            desc.set_text("v7 二进制协议v1.0 + 边缘包裹算法\n"
                          "VECTOR每帧发送(≥10Hz) PING/PONG CTRL/LINE_ERR\n"
                          "启动后触摸屏幕左上角返回")
            desc.set_long_mode(lv.label.LONG.WRAP)
            desc.set_width(lv.pct(90))
            desc.set_style_text_color(lv.color_hex(0x666666), 0)
            desc.align(lv.ALIGN.TOP_MID, 0, 60)

            btn = lv.btn(content)
            btn.set_size(300, 60)
            btn.align(lv.ALIGN.BOTTOM_MID, 0, -40)
            btn.set_style_bg_color(lv.color_hex(0x000000), 0)
            btn.set_style_radius(10, 0)
            btn_label = lv.label(btn)
            btn_label.set_text("启动寻线")
            btn_label.set_style_text_color(lv.color_hex(0xffffff), 0)
            btn_label.center()
            btn.add_event(self._on_start, lv.EVENT.CLICKED, None)
        except Exception as e:
            print("line_follow UI error:", e)

    def _on_start(self, evt):
        try:
            img2 = image.Image(640, 480, image.ARGB8888)
            img2.clear()
            img2.draw_line(20, 30, 50, 30, color=(255, 255, 255), thickness=4)
            img2.draw_line(20, 30, 35, 15, color=(255, 255, 255), thickness=4)
            img2.draw_line(20, 30, 35, 45, color=(255, 255, 255), thickness=4)
            Display.show_image(img2, 0, 0, Display.LAYER_OSD0)

            demo = LineFollowDemo(self.pl, self.uart)
            demo.exce_demo()
            del demo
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
                    title="寻线程序错误",
                    content=str(e),
                    icon_symbol=lv.SYMBOL.WARNING,
                    btn_texts=["确定"],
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
