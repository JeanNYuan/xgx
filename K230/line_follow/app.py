# -*- coding: utf-8 -*-
# ============================================================
# 寻线循迹 App v9-slim（工创赛）
# 赛道逻辑：环形固定路线。转弯=误差闭环自然转向（每 20ms 发转向
#           指令值，弯道/直道全覆盖）；前 3 个十字=触发拿物块进度，
#           后 3 个十字=触发放物块进度（只报事件，行为仍是直行）。
#           物块识别由另一块板+另一摄像头负责。
# 职责边界：本机只干两件事——循线出转向指令值 + 十字事件上报。
# 精简自参考项目 ll-xuyan/k230-dual-line-track-car：
#   保留 = 灰度 ROI 循线、误差滤波、历史轨迹拟合
#   砍掉 = AI kmodel 检测（物块/灯/终点）、障碍蜂鸣、标牌转弯指令、
#          deploy_config/kmodel 依赖（SD 卡不再需要模型目录）
# 串口 = AA55 二进制协议 v1.0（v7.1 已通过 10 项单测的实现）：
#   AA 55 | LEN | CMD | SEQ | PAYLOAD | CRC8(poly 0x07)，小端
#   发送 0x22 STEER  每 20ms：steer i16(-1000~1000, 负=左转 正=右转)
#                            + flags u8(bit0=十字事件 bit1=丢线)
#   发送 0x2F PONG   收到 0x3F PING 立即回（调试用）
#   接收 0x20 CTRL   1=暂停输出 2=恢复 3=重载标定
# ★★ 主控触发式 + V3 会话（2026-12-02）：默认待命不跑、不采图、不发 STEER ★★
#   主控→K230: 文本 `$RUN\n`(旧版兼容) 或 `$RUN,<session>\n`(V3)；
#              `$STOP\n` = 暂停输出(同会话恢复后色环 ID 继续递增)
#   K230→主控: 0x22 STEER 每 20ms (error_px + flags)，
#              另发文本 `$RING,<session>,<event_id>,<color>\n` = 路线色环事件
#   ★ session 变化才清理色环检测/去重状态；同 session 重复 RUN 幂等
#   ★ 检测到色环后继续发循线误差，不自行停机；第2/4个环由 F407 决定接管
# GUI = 我们 v7.1 的 BaseApp 外壳：launcher 图标 + 触摸返回 + 崩溃弹窗(error_log.txt)
# ============================================================
import lvgl as lv
import os, sys, gc, time, _thread, struct
from ybMain.base_app import BaseApp
from machine import TOUCH
import image
from media.sensor import *      # 外壳 OSD 提交用（只 show_image，不 init，与 launcher 显示栈共存）
from media.display import *
from media.media import *

# ★触摸容错：无屏幕/无触摸板 TOUCH(0) 会抛 RuntimeError 导致模块导入失败。
#   HEADLESS 模式本来就不读触摸，打不开就设 None。
try:
    tp = TOUCH(0)
except Exception:
    tp = None

PRINT_DEBUG = False

USE_LAST_ERROR_WHEN_LOST = False   # ★丢线不用旧误差猛打：看不到线就直行
MAX_LOST_KEEP_FRAMES = 0

UART_SEND_INTERVAL_MS = 20

# ---- SD 卡实时调试日志（跑完拔卡拿出来分析）----
DEBUG_LOG_ENABLE   = True
DEBUG_LOG_PATH     = "/sdcard/line_debug.csv"
DEBUG_LOG_INTERVAL = 50      # ms，50=20Hz；改小更密但更占 SD 卡 IO
_debug_log_init    = False
_debug_log_last    = 0


def debug_log(now_ms, fps, line_x, raw_error, send_error, steer, place,
              flags, thr, fit, lost, cross, fiterr, hbest, hcnt, hseen,
              straight=0, cd_left=0):
    """一帧关键参数追加到 SD 卡 CSV；任何异常都吞掉，绝不影响循线主循环。"""
    global _debug_log_init, _debug_log_last
    if not DEBUG_LOG_ENABLE:
        return
    if not _debug_log_init:
        try:
            with open(DEBUG_LOG_PATH, "w") as f:
                f.write("t_ms,fps,line_x,raw_err,send_err,steer,place,flags,thr,fit,lost,cross,fiterr,hbest,hcnt,hseen,straight,cd_left\n")
            _debug_log_init = True
            _debug_log_last = -DEBUG_LOG_INTERVAL
        except Exception:
            return
    if time.ticks_diff(now_ms, _debug_log_last) < DEBUG_LOG_INTERVAL:
        return
    _debug_log_last = now_ms
    try:
        with open(DEBUG_LOG_PATH, "a") as f:
            f.write("%d,%d,%s,%s,%s,%d,%d,%d,%s,%d,%d,%d,%s,%d,%d,%d,%d,%d\n" %
                    (now_ms, int(fps),
                     -1 if line_x is None else line_x,
                     -9999 if raw_error is None else raw_error,
                     -9999 if send_error is None else send_error,
                     steer, place, flags,
                     -1 if thr is None else thr,
                     1 if fit else 0, lost, cross,
                     -9999 if fiterr is None else fiterr,
                     -1 if hbest is None else hbest, hcnt, hseen, straight, cd_left))
    except Exception:
        pass


HISTORY_BUFFER_SIZE = 10
FIT_MODE_MAX_FRAMES = 3    # ★拟合模式基本关掉：丢线最多保持3帧，之后直行
LOST_CONFIRM_FRAMES = 3    # ★连续3帧丢线才判定，防单帧误判

# ★架构重构：K230 只发"感知量"（线的像素误差），控制环(PD)移到 F407 本地。
#   这里不再有任何控制系数，只做轻度滤波去噪，不做误差→转向的映射。
ERROR_PX_MAX = 320       # 画面半宽，误差归一化基准（error_px/320 → ±1）
# ★去掉感知端低通：日志证实双层滤波(K230+F407)造成4~5帧延迟，停车弯转过头。
#   现在发原始 raw_error，抗抖交给 F407 的 omega 滤波 + D 项限幅。
ERROR_SMOOTH_NUM = 100   # 100% = 不滤波，直发原始感知量
ERROR_SMOOTH_DEN = 100

# ---- 十字事件参数（★恢复：遇十字上报，由 F407 停车）----
IGNORE_CROSS         = False  # False=检测十字并报 $CROSS + flags.bit0，F407 收到后停车；True=完全忽略照常循线
CROSS_HOLD_MS        = 200
CROSS_REARM_FRAMES   = 5
CROSS_EVENT_HOLD_MS  = 300
# ★CD 冷却（用户要求）：巡线启动后 2 秒内不允许报十字；每次报完再锁 2 秒。
#   原因：横杠候选(hbest 6~8)常驻，启动瞬间/恢复瞬间画面抖一下就误判成十字。
CROSS_ARM_DELAY_MS   = 2000
# ★十字横线滤波参数：多候选分别跟踪，避免三条横线时位置跳变误触发
HLINE_MIN_RUN        = 3      # 连续黑采样点门限（8px/点，640 基准下 24px）
HLINE_MATCH_PX       = 24     # 同一条横线的 y 容差（实际像素）
HLINE_MIN_FRAMES     = 3      # 同一条横线连续可见帧数（3 帧@25fps≈120ms，够快够稳）
HLINE_JITTER_MAX     = 12     # 同一条横线位置抖动 EMA 上限
HLINE_MAX_BANDS      = 3      # 画面里最多跟踪 3 条横线

# ---- 主控触发式启停 + V3 会话（文本指令）----
# $RUN / $RUN,<session> 开始或继续寻线；$STOP 暂停输出。默认待命。
# 同 session 重复 RUN 幂等；新 session 清理色环检测状态。
RUN_TEXT_BUF = ""            # 文本指令接收缓冲（与 AA55 二进制流分开处理）
SESSION = 0                  # 当前会话号（0=旧版无会话模式）

# ---- V3 路线色环检测参数（降采样 RGB 扫描，640x480 基准）----
RING_SCAN_STEP = 8           # 像素采样步长（越大越快、越小越灵敏）
RING_ROI_BASE = (0, 100, 640, 260)   # 触发 ROI：画面中上部（循线 ROI 在底部，避让）
RING_MIN_PX = 24             # 同色采样点下限（色环最小可见面积）
RING_STABLE_MS = 200         # 稳定保持 200ms 才确认新环
RING_RESEND_MS = 100         # 同一实体重发间隔
RING_REARM_MS = 500          # 离开触发区后重新武装延时
RING_CHROMA = 35             # 颜色通道差阈值（区分彩色 vs 灰度/白色）

# 色环检测器状态（session 变化时整体清零）
ring_event_id = 0            # 下一个要分配的色环事件号（uint16 回绕）
ring_candidate = None        # 当前稳定候选颜色
ring_candidate_ms = 0
ring_latched = False         # 当前是否有已锁定的实体（继续发同 ID）
ring_latched_color = None
ring_last_tx_ms = 0
ring_last_seen_ms = 0        # 上次检测到色环的时刻，用于离开重武装


# =====================================================
# 灰度巡线参数
# =====================================================
BASE_WIDTH = 640
BASE_HEIGHT = 480

BLACK_GRAY_THRESHOLD = 50       # 初值，主循环每帧由 Otsu 自适应更新

SCAN_X_STEP = 5
# ★细线干扰过滤：line_x 相邻帧跳变超过 MAX_LINE_JUMP_PX 视为误检（细线/噪点），
#   忽略该帧、沿用上一帧值。停车弯实测线在5帧内从右扫到左，正常连续变化不会这么大。
MAX_LINE_JUMP_PX = 120
LINE_REACQUIRE_FRAMES = 3   # 跳变后重新捕获：连续N帧位置稳定才采信（防单帧细线）
LINE_COAST_MAX_FRAMES = 6   # 丢线后最多沿用旧位置N帧，之后认输输出None（真丢线直行）
# ★直道判定：3 个扫描行 center_x 最大漂移超过此值视为弯道(斜线)。
#   十字只在直道出现，弯道主线横穿 ROI 会被误判成横杠，用竖直度过滤。
LINE_STRAIGHT_MAX_DRIFT_PX = 20
_last_line_x = None         # 最后一次有效线位置（★丢线也保留，供恢复时比对）
_reacquire_count = 0        # 重新捕获连续帧计数
_reacquire_candidate = None # 重新捕获的候选位置
_coast_frames = 0           # 连续丢线帧计数
SCAN_H_STEP = 8

MIN_LINE_POINTS = 5

# ★ 单线赛道适配（模拟验证版）：底部中央单 ROI 直接找线中心，
#   替换参考项目的双线 ROI + LINE_SPACE 虚拟中线（我们赛道只有一条胶带）
LINE_ROI_BASE = (60, 400, 520, 80)
# ★十字横线检测 ROI：原来 (270,20,100,100) 只覆盖画面最上方一条窄带，
#   实际十字横杠经常不在那里，导致 has_horizontal_line 永远 False。
#   改为覆盖画面中部大片区域，靠"连续横向黑像素"区分横杠和竖线。
HORIZONTAL_ROI_BASE = (240, 60, 160, 360)
# 最近一帧横线检测的最佳连续黑像素数（仅调试日志用）
_hline_best_count = 0
# 多横线跟踪器（每条横线独立跟踪，避免三条横线之间跳变污染滤波）
_hline_tracks = []
_hline_selected = None

CALIB_CENTER_BASE = 320

# ---- Otsu 自适应阈值（PC 模拟证明固定 50 在实际画面下完全失效）----
# 参考找线函数内部灰度公式 = (R+2G+B)>>2，阈值必须同空间；
# CanMV get_histogram 对 RGB888 支持不确定 → 手写采样直方图 Otsu（同一灰度空间）
GRAY_THRESH = 60                # Otsu 失败兜底
OTSU_SAMPLE_ROI = (60, 300, 520, 180)   # 采样区：底部找线区+背景（线/地面分布足够）
OTSU_STEP = 10                  # 采样步长（10x10 → 约 936 点，均摊成本低）
OTSU_INTERVAL = 4               # 每 4 帧重算一次，EMA 平滑，其余帧沿用
_otsu_cnt = 0
_otsu_thr = None


# =====================================================
# E 值缩放和平滑参数
# =====================================================
ERROR_GAIN_NUM = 25
ERROR_GAIN_DEN = 100

ERROR_FILTER_NUM = 20
ERROR_FILTER_DEN = 100

ERROR_MAX_STEP = 8   # 240mm/s：误差单帧变化上限 8，防转向慢半拍


# =====================================================
# 显示与绘图开关
# =====================================================
DRAW_LINE_INFO = False   # ★无 GUI 版：不画任何 OSD/调试叠加层
HEADLESS = True          # ★无 GUI 版：不读触摸、不响应点击

rgb888p_size = [640, 480]   # launcher 的 PipeLine AI 通道就是 640x480


# =====================================================
# 串口打包
# =====================================================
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
    """AA55 二进制协议 v1.0：组帧(发送) + 字节流状态机(接收)"""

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

    def error(self, error_px, flags):
        """0x22 ERROR: 线的像素误差 i16(-320~320, 负=线在左 正=线在右) + flags u8
        ★架构重构：K230 只发感知量，PD 控制移到 F407 本地。
        flags: bit0=十字事件 bit1=丢线"""
        v = min(ERROR_PX_MAX, max(-ERROR_PX_MAX, int(error_px)))
        return self._frame(0x22, struct.pack("<hB", v, flags & 0xFF))

    def pong(self, ts, state):
        """0x2F PONG: ts u16, state u8"""
        return self._frame(0x2F, struct.pack("<HB", ts & 0xFFFF, state & 0xFF))

    def cross_text(self, n):
        """★十字事件文本帧（主控好解析）：$CROSS,<n>\n"""
        return ("$CROSS,%d\n" % n).encode()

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


# =====================================================
# E 处理函数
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
# 历史轨迹拟合函数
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
# V3 路线色环检测（降采样 RGB 扫描，返回稳定颜色 R/G/B 或 None）
# =====================================================
def ring_color_at(r, g, b):
    """按 RGB 通道差判彩色（LAB 在降采样字节流上不可用，这里用 RGB 近似）。
    返回 'R'/'G'/'B' 或 None。色环为饱和色，灰度赛道/黑线/白底都不命中。"""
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
    """扫描触发 ROI，返回像素数最多的颜色（R/G/B）或 None。
    只返回颜色不定位：色环事件只需颜色+ID，坐标由稳定/去重状态机处理。"""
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
    """新 session：清理色环检测/去重/ID 状态。"""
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
    print(">>> 新会话 session=%d，色环状态已清零" % session)


def send_ring(event_id, color):
    """上报路线色环事件：$RING,<session>,<event_id>,<color>\\n"""
    if not SESSION:
        return                   # 旧版无会话模式不发 RING
    try:
        uart.write(("$RING,%d,%d,%s\n" % (SESSION, event_id & 0xFFFF, color)).encode())
    except Exception:
        pass


def update_ring_detector(detected, now_ms):
    """色环状态机：稳定 200ms 确认新实体、同实体每 100ms 重发同 ID、
    离开 500ms 后重新武装。返还是否刚分配了新事件（仅用于日志）。"""
    global ring_candidate, ring_candidate_ms, ring_latched, ring_latched_color
    global ring_last_tx_ms, ring_last_seen_ms, ring_event_id
    if detected is None:
        if ring_last_seen_ms and time.ticks_diff(now_ms, ring_last_seen_ms) >= RING_REARM_MS:
            ring_latched = False
            ring_latched_color = None
            ring_candidate = None
        return False
    ring_last_seen_ms = now_ms
    # 同一实体持续可见：继续重发同 ID（颜色一致）
    if ring_latched and detected == ring_latched_color:
        if time.ticks_diff(now_ms, ring_last_tx_ms) >= RING_RESEND_MS:
            send_ring(ring_event_id, ring_latched_color)
            ring_last_tx_ms = now_ms
        return False
    # 候选颜色变化（新实体或颜色抖动）：重新计时稳定窗口
    if ring_candidate != detected:
        ring_candidate = detected
        ring_candidate_ms = now_ms
        ring_latched = False
        return False
    if time.ticks_diff(now_ms, ring_candidate_ms) < RING_STABLE_MS:
        return False
    # 稳定够 200ms：分配新事件 ID 并锁存
    if ring_latched:
        return False
    ring_event_id = (ring_event_id + 1) & 0xFFFF
    ring_latched = True
    ring_latched_color = detected
    ring_last_tx_ms = now_ms
    send_ring(ring_event_id, detected)
    print(">>> 路线色环 #%d 颜色=%s" % (ring_event_id, detected))
    return True


# =====================================================
# 图像格式判断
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
# 灰度巡线核心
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
    """返回 3 个扫描行各自的线中心 x（无线的行给 None）。

    用于判断主线是否竖直（直道）：直道上 3 行 center_x 几乎相同，
    弯道上斜线会明显漂移。十字只可能出现在直道，用这个判据过滤弯道误判。
    """
    x, y, w, h = roi
    scan_ys = [y + h * 2 // 3, y + h * 3 // 4, y + h * 7 // 8]
    x_end = x + w
    centers = []

    for yy in scan_ys:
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

        if best_count >= MIN_LINE_POINTS:
            centers.append(best_start + (best_count * SCAN_X_STEP) // 2)
        else:
            centers.append(None)

    return centers


def is_line_near_vertical(centers):
    """主线是否近似竖直（直道）。3 行至少 2 行有线，且相邻中心 x 漂移小。"""
    valid = [c for c in centers if c is not None]
    if len(valid) < 2:
        return False
    return max(valid) - min(valid) <= LINE_STRAIGHT_MAX_DRIFT_PX


def get_horizontal_bands(img, roi, layout, line_x=None):
    """找出画面中全部横向黑杠候选（最多 HLINE_MAX_BANDS 条）。

    开机瞬间整幅画面可能是黑的：此时一行会全是黑点，必须当成无效帧丢掉，
    否则最简单的 run 门限会在摄像头稳定前直接误报十字。
    """
    global _hline_best_count
    x, y, w, h = roi
    x_end = x + w
    y_end = y + h
    max_samples = (w + SCAN_H_STEP - 1) // SCAN_H_STEP  # 整行采样点数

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
        # ★硬约束：真正的十字横杠必须跨过当前主线。画面里其它横线不算。
        crosses_line = True
        if line_x is not None:
            crosses_line = (best_start - SCAN_H_STEP * 2 <= line_x <=
                            best_end + SCAN_H_STEP * 2)
        # 整行全黑 = 无效帧；普通竖线只有 1~2 点；3 点以上才像横杠
        if (row_best >= HLINE_MIN_RUN and row_best < max_samples and
                crosses_line):
            rows.append((yy, row_best))

    _hline_best_count = best_run

    # 相邻行合并成一条横杠（横杠有厚度，会占 1~3 个扫描行）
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
                          "y_sum": yy, "n": 1})

    bands.sort(key=lambda b: b["strength"], reverse=True)
    return bands[:HLINE_MAX_BANDS]


def get_horizontal_line_from_gray(img, roi, layout):
    """兼容旧调用：返回最强横杠的 y（没有则 None）。"""
    bands = get_horizontal_bands(img, roi, layout)
    return bands[0]["y"] if bands else None


def update_hline_tracker(bands, now_ms, line_valid):
    """多横线时间滤波：每条候选独立跟踪，只有稳定的一条才允许报十字。

    返回 True 表示当前存在一条"持续足够久、位置不跳、且寻线有效"的横杠。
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
            continue                      # 本帧新建/更新，不算丢失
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
    return best is not None


# =====================================================
# ★ Otsu 自适应阈值（与找线函数同一灰度空间 (R+2G+B)>>2）
# =====================================================
def compute_otsu_threshold(img, roi, layout):
    """采样直方图 + 类间方差最大化的 Otsu。"""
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
    """主循环每帧调用：间隔重算 Otsu + EMA 平滑，更新 BLACK_GRAY_THRESHOLD。"""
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
    """★ 单线赛道适配版（模拟验证逻辑）：
    底部中央单 ROI 直接找线中心，error = line_x - 标定中心。
    横杠检测原样保留。不再使用双线 ROI/LINE_SPACE 虚拟中线。"""
    sx = cam_w / BASE_WIDTH
    sy = cam_h / BASE_HEIGHT

    line_roi = limit_roi(scale_roi(LINE_ROI_BASE, sx, sy), cam_w, cam_h)
    horizontal_roi = limit_roi(scale_roi(HORIZONTAL_ROI_BASE, sx, sy), cam_w, cam_h)

    line_x = get_vertical_line_position_from_gray(img, line_roi, layout)

    # ★细线误检过滤（停车弯两条细线干扰修复）
    # 原理：细线是单帧/偶发跳变，主线是连续稳定的。单帧跳变忽略，
    #       连续 N 帧都在相近位置才认定为真的线（无论新旧位置）。
    global _last_line_x, _reacquire_count, _reacquire_candidate, _coast_frames
    if line_x is None:
        # 丢线：清捕获计数，保留 _last_line_x 短暂沿用（防细线导致的间歇丢线抖动）
        _reacquire_count = 0
        _reacquire_candidate = None
        _coast_frames += 1
        if _last_line_x is not None and _coast_frames <= LINE_COAST_MAX_FRAMES:
            line_x = _last_line_x   # 短时丢线：沿用最后位置，保持转向连续性
        else:
            line_x = None           # 长时丢线：认输，真丢线（F407 直行）
            _last_line_x = None
    else:
        _coast_frames = 0
        if _last_line_x is not None and abs(line_x - _last_line_x) <= MAX_LINE_JUMP_PX:
            # 位置连续 → 直接采信
            _last_line_x = line_x
            _reacquire_count = 0
            _reacquire_candidate = None
        else:
            # 位置突变（细线 or 车偏后重新看到线）→ 需连续 N 帧稳定才采信
            if (_reacquire_candidate is not None and
                    abs(line_x - _reacquire_candidate) <= MAX_LINE_JUMP_PX // 2):
                _reacquire_count += 1
            else:
                _reacquire_count = 1
            _reacquire_candidate = line_x
            if _reacquire_count >= LINE_REACQUIRE_FRAMES:
                _last_line_x = line_x   # 连续稳定，确认是新位置
                _reacquire_count = 0
                _reacquire_candidate = None
            else:
                line_x = _last_line_x   # 未确认，沿用旧位置

    hline_bands = get_horizontal_bands(img, horizontal_roi, layout, line_x)
    horizontal_line_y = hline_bands[0]["y"] if hline_bands else None

    # ★直道判定：主线竖直才允许十字（十字只出现在直道、横杠垂直于主线）
    line_centers = get_line_centers_per_row(img, line_roi, layout)
    line_straight = is_line_near_vertical(line_centers)

    place = 1 if line_x is None else 0
    error = None if line_x is None else int((line_x - CALIB_CENTER_BASE * sx) / sx)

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
        # ---- 兼容旧键（主循环/标注引用）----
        "left_x": None,
        "right_x": None,
        "Ld": 999 if place else 0,
        "Rd": 999 if place else 0,
        "virtual_mid": line_x,
        "left_roi": line_roi,
        "right_roi": line_roi
    }


# =====================================================
# 绘图函数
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
    right_roi = line_state["line_roi"]      # 单线版：left/right 同一 ROI（兼容旧引用）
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
# 主循环（他的 try/while/finally 原样，仅 4 处运行环境适配，见注释）
# =====================================================
def run_refcar(pl, uart, proto):
    try:
        # ★ pl/uart 均为 launcher 的实例（GUI 启动环境），禁止 create/deinit/destroy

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

        # ★主控触发式：默认待命，收到 $RUN 才开跑
        global RUN_TEXT_BUF
        running = False
        cross_count = 0          # 累计报给主控的十字数

        # 十字事件状态机（★按时间 0.2 秒确认）
        cross_start_ms = 0       # 横线开始出现的时刻（0=未在检测）
        cross_rearm = 0          # 横线消失计数
        cross_armed = True       # 同一十字只报一次
        cross_event_until = 0    # flags.bit0 保持截止时刻
        cross_track = None       # 当前正在计时的横线跟踪对象（换线即重新计时）
        # ★CD：巡线启动时刻 + 上次十字触发时刻。启动后 2s 或触发后 2s 内都不报。
        #   同 session 重复 $RUN 不重置启动时刻（主控每 500ms 重发，重置会永远不触发）。
        cross_cd_start_ms = 0     # 0=尚未启动；首次 $RUN 时置 time.ticks_ms()
        cross_last_fire_ms = 0    # 0=尚未触发过；首次 $RUN 时与 start 对齐
        cd_left = 0               # 本帧剩余 CD(ms)，写日志用

        # 输出暂停（0x20 CTRL）
        paused = False

        error_history = []
        fit_mode_active = False
        fit_mode_frames = 0
        current_fit_error = 0
        smooth_error_px = 0   # 感知量轻度滤波状态（去噪，非控制）

        while True:
            # ★ 触摸返回 launcher：无 GUI 版完全不读触摸、不接受点击
            if not HEADLESS:
                point = tp.read(1)
                if len(point):
                    tpt = point[0]
                    if tpt.event == TOUCH.EVENT_DOWN and tpt.x < 100 and tpt.y < 100:
                        print("触摸返回 launcher")
                        raise KeyboardInterrupt

            # ---- ★主控触发式：待命时不采图/不跑，只等 $RUN ----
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
                            # V3: $RUN,<session>；旧版纯 $RUN 也兼容（session=0）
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
                            # ★CD 从"真正开始跑"算起；同 session 重复 $RUN 不重置
                            if cross_cd_start_ms == 0:
                                cross_cd_start_ms = time.ticks_ms()
                                cross_last_fire_ms = cross_cd_start_ms
                                # 启动时清掉多横线跟踪器，避免上一轮残留横杠立刻触发
                                # 只原地清空列表；_hline_selected 每帧由 tracker 重算，不必动
                                _hline_tracks[:] = []
                                print(">>> 十字CD 启动 %dms 内不触发" % CROSS_ARM_DELAY_MS)
                            print(">>> $RUN 开始寻线 session=%d (已报十字 %d)" % (SESSION, cross_count))
                        elif ln == "$STOP":
                            # V3: STOP 暂停输出；同会话恢复后色环 ID 继续递增，不清理会话
                            running = False
                            print(">>> $STOP 暂停输出（session=%d，保留色环状态）" % SESSION)
                time.sleep_ms(5)
                continue

            # ---- 接收电控指令（0x20 CTRL / 0x3F PING→回 PONG / 文本 $RUN/$STOP）----
            try:
                rx = uart.read()
            except Exception:
                rx = None
            if rx:
                # 文本指令（奔跑中也能收到 $STOP 立即停机）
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
                        print(">>> $RUN (已在运行，session=%d)" % SESSION)
                    elif ln == "$STOP":
                        running = False
                        print(">>> $STOP 暂停输出（保留 session=%d 色环状态）" % SESSION)
                for cmd, payload in proto.feed(rx):
                    if cmd == 0x20 and len(payload) >= 1:
                        if payload[0] == 1:
                            paused = True
                            print("CTRL: 暂停输出")
                        elif payload[0] == 2:
                            paused = False
                            print("CTRL: 恢复输出")
                        elif payload[0] == 3:
                            last_valid_error = 0
                            smooth_error_px = 0
                            error_history = []
                            lost_count = 0
                            print("CTRL: 重载标定")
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
            # 1. 灰度巡线（单线适配：Otsu 自适应阈值 + 底部中央单 ROI）
            # -----------------------------
            update_threshold(img, layout)
            line_state = get_line_state(img, cam_w, cam_h, layout)
            now_ms = time.ticks_ms()
            # ★十字判据：只在寻线有效、且主线竖直(直道)时采信。
            #   十字只出现在直道、横杠垂直于主线；弯道斜线横穿 ROI 会伪装成横杠，
            #   用主线竖直度过滤（3 扫描行 center_x 漂移 <= 阈值）。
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
            # 2. 历史轨迹拟合逻辑（他的算法原样，去掉 turn_state 依赖）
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

                # ★丢线不拟合、不按旧误差猛打：连续 LOST_CONFIRM_FRAMES 帧
                #   才短暂保持一次方向，之后一律直行等线回来。
                if (
                    place == 1 and
                    lost_count == LOST_CONFIRM_FRAMES and
                    not fit_mode_active and
                    USE_LAST_ERROR_WHEN_LOST
                ):
                    fit_mode_active = True
                    fit_mode_frames = 0
                    current_fit_error = fit_virtual_error(error_history)
                    print("进入历史轨迹拟合模式，拟合误差：", current_fit_error)

                if fit_mode_active:
                    fit_mode_frames += 1

                    if fit_mode_frames > FIT_MODE_MAX_FRAMES:
                        fit_mode_active = False
                        send_error = 0
                        line_state["error"] = 0
                        print("拟合模式超时，退出")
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
            # 2.5 V3 路线色环检测（降采样 RGB + 稳定/去重状态机）
            #     检出色环不影响循线：error_px 照常发，是否停车由 F407 决定。
            # -----------------------------
            if SESSION:
                detected_ring = detect_ring_color(img, cam_w, cam_h, layout)
                update_ring_detector(detected_ring, now_ms)

            # -----------------------------
            # 3. 十字事件状态机（每个十字只报一次，事件保持 300ms）
            # -----------------------------
            # ★CD 冷却：启动后 2s 内、以及每次触发后 2s 内，都禁止报十字。
            #   取两个剩余时间的较大者；cross_cd_start_ms=0 表示还没收到 $RUN。
            cd_left = 0
            if cross_cd_start_ms:
                cd_left = max(
                    CROSS_ARM_DELAY_MS - time.ticks_diff(now_ms, cross_cd_start_ms),
                    CROSS_ARM_DELAY_MS - time.ticks_diff(now_ms, cross_last_fire_ms))
                if cd_left < 0:
                    cd_left = 0

            if IGNORE_CROSS:
                # ★第一步：彻底忽略十字——不清零 cross_rearm、不 self-stop，
                #   不报 $CROSS，flags.bit0 也不置位。管它有没有横杠都照常跑。
                cross_start_ms = 0
                cross_event_until = 0
                cross_track = None
            elif cd_left > 0:
                # ★CD 中：连计时都不做，回来后从零开始确认一条稳定横线
                cross_start_ms = 0
                cross_track = None
            elif has_horizontal_line:
                cross_rearm = 0
                # ★换了一条横线就重新计时，避免三条横线之间跳变累计成一次事件
                selected = _hline_selected
                if selected is not cross_track:
                    cross_track = selected
                    cross_start_ms = now_ms
                # ★跟踪器已做"连续3帧+抖动滤波"确认，这里不再额外叠加 200ms 延时，
                #   否则 360mm/s 下会慢半拍冲过十字。确认即触发。
                if cross_armed and cross_track is not None:
                    cross_armed = False
                    cross_count += 1
                    cross_event_until = now_ms + CROSS_EVENT_HOLD_MS
                    cross_last_fire_ms = now_ms   # ★触发后重新锁 2 秒 CD
                    print(">>> 十字事件 #%d 确认 y=%d run=%d seen=%d jitter=%.1f"
                          % (cross_count, selected["y"], selected["strength"],
                             selected["seen"], selected["jitter"]))
                    # ★只发 $CROSS 文本帧让主控计数。
                    #   2026-12-03 10:50 删掉原来强制发的 proto.error(0,0x01)：
                    #   那帧 error=0 会让 F407 瞬间直行打乱转向（弯道甩出去），
                    #   而且 F407 十字已改成只计数不停车，不再需要它。
                    try:
                        uart.write(proto.cross_text(1))  # 固定发1：主控只关心"有十字"，避免计数超9变两位数
                    except Exception:
                        pass
                    # ★不自停：继续采图发正常 STEER（带真实误差），巡线不中断。
            else:
                cross_start_ms = 0
                cross_track = None
                if not cross_armed:
                    cross_rearm += 1
                    if cross_rearm >= CROSS_REARM_FRAMES:
                        cross_armed = True
                        print("十字事件重新武装")

            cross_event = 1 if time.ticks_diff(cross_event_until, time.ticks_ms()) > 0 else 0

            # -----------------------------
            # 4. 感知量（K230 只报告"线在哪"，不做任何控制映射）
            #    error_px = 线的像素误差(-320~320)，轻度低通仅去像素抖动。
            #    PD 控制环已在 F407 本地执行，这里没有 STEER_P/D 等控制系数。
            #    丢线 -> 0（直行等线回来）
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
            latest_flags = (1 if cross_event else 0) | (2 if place == 1 else 0)

            # SD 卡实时日志：把这一帧的感知/决策参数落盘，跑完拔卡分析
            # 第6列沿用 steer 位置，现在记的是 error_px（感知量）
            debug_log(now_ms, clock.fps(), line_state["line_x"],
                      raw_error, send_error, latest_error_px, place,
                      latest_flags, BLACK_GRAY_THRESHOLD,
                      fit_mode_active, lost_count, cross_event,
                      current_fit_error, line_state["hline_best"],
                      line_state["hline_count"],
                      _hline_selected["seen"] if _hline_selected else 0,
                      1 if line_state["line_straight"] else 0,
                      cd_left)

            # -----------------------------
            # 5. 绘制显示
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
            # 6. 定时发送串口（20ms 周期，AA55 0x22 STEER）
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
        print("\n程序停止")

    except Exception as e:
        print("程序报错：", e)

    finally:
        # ★ uart/pl 都是 launcher 的，退出 App 不能 deinit/destroy（否则 launcher 死）
        print("资源已释放")

# =====================================================
# GUI 外壳（我们 v7.1 同款：launcher 注册 + 触摸返回 + 崩溃弹窗）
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
        super().__init__(app_manager, name="寻线循迹", icon=img_bg)
        self.uart = getattr(app_manager, "uart", None)
        self.pl = app_manager.pl

    def initialize(self):
        # ★ 无描述页：点图标直接开跑（2026-11-25 用户要求去掉介绍/启动页）
        self._on_start(None)

    def _on_start(self, evt):
        try:
            # ★ 真机 launcher 环境没有 Display 全局（2026-11-25 实机崩溃定位：
            #   原 Debug 箭头覆盖层 Display.show_image 在此 NameError，
            #   把 run_refcar 整个拦掉）。OSD 统一走 pl.osd_img，勿用 Display。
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
