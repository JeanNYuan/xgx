# -*- coding: utf-8 -*-
# ============ 第二块 K230：物块/放料环识别 + 抓取对位（V3 任务协议） ============
# 功能：按 F407 下发的阶段识别物块或放料环，持续上报相对机械爪准心的偏差与对准状态。
#   阶段 1~3 取料：找最靠右的未取物块，上报实际颜色（R/G/B）
#   阶段 4~6 放料：按 target 指定颜色找放料环
# 串口协议（V3，每 ~20ms 一条）：
#   接收 $PHASE,<session>,<phase>,<target>\n   phase=1~6，取料 target=?，放料 target=R/G/B
#          $STOP\n                              暂停输出；同会话恢复不清对准/排除状态
#   发送 $P,<session>,<phase>,<color>,<dx>,<dy>,<deg_x100>,<aligned>,<state>\n
#         color  = 实际识别 R/G/B；未找到为 ?（不能照抄 target）
#         dx,dy  = 目标中心 − 准心(160,120)，右/下为正；deg_x100 = atan(dx/F_PX)*100
#         aligned= 1/0；state = 1 跟踪 / 2 已对准 / 8 丢失
#   对准门槛：取料 |dx|<=6 |dy|<=8 |deg|<=300 连续 3 帧；放料 deg<=200 连续 4 帧
#   ★ dy 上报取反：6 号龙门架电机实际转向与 dy 约定相反（用户实测，F407 不便改）。
#     这是 V3 原始图像坐标的一处明确偏离；若以后在 F407 统一校准了驱动符号，须同步去掉。
# =============================================================

# ---- 用户可调参数 ----
DEBUG_MODE   = True
GRAB_SLOT    = 1        # 抓取目标工位：0=左 1=中 2=右（仅 TARGET_COLOR=None 时生效）
RING_MODE    = False    # 放料圆环模式（$MODE,RING 进入 / $MODE,BLOCK 退出）
TARGET_COLOR = None     # 颜色目标模式："R"/"G"/"B"=按颜色锁定（电控 $TARGET,<色> 下发，
                        # 从右往左逐个抓时用它，块不在家/残缺/出画都跟得住）；None=按工位（可被 $SLOT 指令切换）
SLOT_X       = [85, 160, 235]   # 三个工位中心 x（标定后填入实际值）
SLOT_TOL     = 40       # 色块质心距工位中心的最大距离
AREA_MIN     = 2500     # 最小色块面积(px^2)（320x240 下 44x40 块≈1800，留余量按实调）
STABLE_N     = 3        # 色序稳定 N 帧才上报（对位偏差不受此限制，连续发）

# ---- 对位参数（★上车标定）----
F_PX          = 260.0   # 焦距(px)：物块横向偏移 dx 像素 → 偏角=atan(dx/F_PX)。
                         # 标定：把物块摆在已知横向偏移 L(cm) 处、相机高 H(cm)，
                         # 理论偏角=degrees(atan(L/H))，反推 F_PX=dx/tan(角)
ALIGN_TOL_DEG = 3.0     # 水平偏角容差（度）：|deg|<=此值算对准
DY_TOL_PX     = 8       # 纵向容差(px)：与 F407 的 BLOCK_DY_DEADZONE=8 对齐，避免提前报对准让龙门架停在中途
ALIGN_HOLD_N  = 3       # 对准条件连续 N 帧成立才置 aligned=1（防边界抖动）
SEND_MS       = 20      # 流式上报节流(ms)

# ---- 调试：每秒存一帧【原始】画面到 SD 卡（现场图像分析用，默认关）----
# 用户已看完帧图，调试结束关掉，避免 SD 卡写入拖慢识别。
FRAME_SAVE_ENABLE  = False
FRAME_SAVE_MS      = 1000          # 存帧间隔(ms)
FRAME_SAVE_DIR     = "/sdcard/frames"

# ---- 调试：上电自动识别（不等 F407 发 $PHASE）+ 画真实检测框 ----
# True = 上电就进入取料识别态并画框，方便直接看识别结果；F407 的 $PHASE 到来后照常接管。
AUTO_RUN       = True
AUTO_SESSION   = 1       # 自动识别用的会话号（非0才会发 $P）
AUTO_PHASE     = 1       # 1~3 取料：找最靠右未取物块

# ---- 上电调试：第二块（中间块）轨迹记忆 + 颜色投票滤波 ----
# 车一直前进：真实物块会连续出现很多帧后逐渐移出画面；
# 只闪一两帧的通常是误识别/颜色抖动，直接丢掉，不计入物块序号。
MID_MIN_FRAMES = 5       # 第一块需连续 >=5 帧才计数，过滤一闪而过的误检
MID_SECOND_MIN_FRAMES = 1  # 回退检测到的新块=明确是新物块进画，单帧即计数(蓝块可能只闪1-2帧)
MID_MAX_GAP_MS = 350     # 丢失超过 350ms 认为当前物块已出画
MID_SAME_PX    = 80      # 新块特征 = cx 大幅回退（上一块从右侧出画，新块从左侧进画）
MID_CROSS_BAND = 30      # cx 进入中心 ±30px 即视为物块到达车正前方
MID_HOLD_N     = 1       # 物块快速掠过中心，单帧确认即可（原 3 帧不可能满足）
MID_TARGET_NO  = 2       # 第 2 次真实经过 = 中间那块

# ---- 上电调试日志：落盘 SD 卡，拔卡即可看第二块跟踪为什么没停 ----
# 每 200ms 一行状态；锁定第二块 / 上报对准(state=2) 时立即写事件行。
MID_LOG_ENABLE = True
MID_LOG_MS     = 100
MID_LOG_PATH   = "/sdcard/mid_debug.log"
_mid_log_last  = 0

# ---- 放料圆环模式（$MODE,RING 进入，$TARGET,<色> 选环）----
# 图纸上 3 个固定【彩色】虚线多层圆环 = 放置点：红环放红块、黄环放黄块、
# 蓝环放蓝块——颜色即身份，电控用 $TARGET,<R/Y/B> 指定当前要放的环。
# 已放的环（环心叠了同色实心块）自动剔除。放置容差比抓取紧：
RING_ALIGN_TOL_DEG = 2.0
RING_DY_TOL_PX     = 10
RING_HOLD_N        = 4
RING_AREA_MIN      = 300    # 环带合并后面积下限
RING_MERGE_MARGIN  = 9      # 虚线段合并距离（只焊虚线缺口，别把层间隙填死）
RING_R_MIN, RING_R_MAX = 18, 50   # 环外接圆半径范围(px)（标定后收紧）
RING_CORE_AREA     = 80    # 环心 16x16 内同色面积 ≥ 此值 = 已放置
HELD_BLOCK_XY = (160, 158)  # 爪上拎着物块的画面位置（检测时忽略该区域需在标定时避开）

# LAB 阈值 (l_lo,l_hi,a_lo,a_hi,b_lo,b_hi) —— CanMV K230 是 LAB 空间
# ★ 换真机后务必用现场光照重新标定（方法见 README）
LAB_TH = {
    "R": [(20, 70, 20, 60, 5, 45)],       # 红（LAB 两区间合并见 find_color）
    "G": [(20, 70, -45, -12, 0, 50)],    # 绿（a 强负、b 中性；★现场光照重标）
    "B": [(20, 95, -20, 45, -70, -15)],   # 蓝（b 强负为主判据、a 放宽；app.py 实拍验证值）
}
W, H = 320, 240
GRAB_X, GRAB_Y = 160, 120  # 机械爪基准点：移到画面正中（原 200 偏下）

UART_ID, UART_BAUD = 1, 115200   # ★K230 物块板用 UART1（IO9=TX / IO10=RX）

import time, math
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *
import image, os

sensor = None
uart = None
last_save_ms = 0       # 存帧节流时间戳
frame_seq = 0          # 存帧序号（启动时从 SD 卡续接，避免覆盖上一轮）
os.exitpoint(os.EXITPOINT_ENABLE)


def init():
    global sensor, uart
    fpioa = FPIOA()
    fpioa.set_function(9, FPIOA.UART1_TXD)   # ★UART1 TX → IO9
    fpioa.set_function(10, FPIOA.UART1_RXD)  # ★UART1 RX → IO10
    uart = UART(UART_ID, UART_BAUD)
    sensor = Sensor(width=W, height=H)
    sensor.reset()
    sensor.set_framesize(width=W, height=H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    # ★固件兼容：部分 K230 固件的 Sensor 没有这些手动设置方法，缺则跳过用默认。
    try:
        sensor.set_auto_exposure(False, exposure_us=20000)  # 固定曝光
    except Exception:
        pass
    try:
        sensor.set_auto_gain(False, gain_db=8)
    except Exception:
        pass
    try:
        sensor.set_auto_wb(False, rgb_gain_db=(60, 60, 60))  # ★ 关自动白平衡，颜色才稳
    except Exception:
        pass
    if DEBUG_MODE:
        Display.init(Display.ST7701, width=640, height=480, to_ide=True)
    MediaManager.init()
    sensor.run()
    init_frame_saver()


def init_frame_saver():
    """建立存帧目录并从已有 frame_*.jpg 续接序号，避免多轮采集互相覆盖。"""
    global frame_seq
    try:
        os.mkdir(FRAME_SAVE_DIR)
    except Exception:
        pass    # 目录已存在
    try:
        names = os.listdir(FRAME_SAVE_DIR)
        for n in names:
            if n.startswith("frame_") and n.endswith(".jpg"):
                try:
                    v = int(n[6:-4])
                    if v > frame_seq:
                        frame_seq = v
                except ValueError:
                    pass
    except Exception:
        pass
    print(">>> 存帧调试：目录=%s 起始序号=%d 间隔=%dms"
          % (FRAME_SAVE_DIR, frame_seq + 1, FRAME_SAVE_MS))


def save_frame(img):
    """每秒把【原始帧】（未画调试框）存成 JPG 到 SD 卡。失败不影响识别主流程。"""
    global last_save_ms, frame_seq
    if not FRAME_SAVE_ENABLE:
        return
    now = time.ticks_ms()
    if last_save_ms and time.ticks_diff(now, last_save_ms) < FRAME_SAVE_MS:
        return
    last_save_ms = now
    frame_seq += 1
    path = "%s/frame_%04d.jpg" % (FRAME_SAVE_DIR, frame_seq)
    try:
        img.save(path)
        print(">>> 存帧 %s" % path)
    except Exception as e:
        print(">>> 存帧失败 %s: %s" % (path, e))


def find_color(img, key):
    """按 LAB 阈值找最大色块（圆形物块），返回 (cx, cy, w, h, blob) 或 None"""
    ths = LAB_TH[key]
    blobs = img.find_blobs(ths, area_threshold=AREA_MIN, merge=True, margin=20)
    best = None
    for b in blobs:
        # ★ 圆形度过滤：圆形物块宽高比接近 1（斜视角略扁，放宽到 0.7~1.4）
        ar = b.w() / max(b.h(), 1)
        if 0.7 <= ar <= 1.4 and (best is None or b.pixels() > best.pixels()):
            best = b
    if best is None:
        return None
    return best.cx(), best.cy(), best.w(), best.h(), best


def detect(img):
    """返回 (order, slots{idx:(color,cx,cy,blob)}, vis)"""
    slots = {}
    for key in "RGB":
        r = find_color(img, key)
        if r is None:
            continue
        cx, cy, w, h, blob = r
        dists = [abs(cx - sx) for sx in SLOT_X]
        i = min(range(3), key=lambda k: dists[k])
        if dists[i] > SLOT_TOL or i in slots:
            continue
        slots[i] = (key, cx, cy, blob)
    # ★ 用显式 list 构造：MicroPython 的 str.join() 对生成器不稳定（会抛
    #   "join expects a list of str/bytes objects"），先聚成 list of str 再 join。
    order_chars = []
    for i in range(3):
        entry = slots.get(i)
        order_chars.append(entry[0] if entry is not None else "?")
    order = "".join(order_chars)
    return order, slots


def find_rightmost_block(img):
    """★抓取模式目标选择：画面只有一个物块就直接对准；多个则对准最靠右的那个。
    不依赖工位归属、不要求物块靠近中线（原版写死 GRAB_SLOT=1 中工位才追）。
    三色各取最大块后按 cx 比较。返回 (cx, cy, key, blob) 或 None。"""
    best = None
    for key in "RGB":
        r = find_color(img, key)
        if r is None:
            continue
        cx, cy, w, h, blob = r
        if best is None or cx > best[0]:
            best = (cx, cy, key, blob)
    return best


def find_rings(img, key):
    """按颜色检测虚线多层圆环（彩环版）：环颜色 = LAB_TH[key]。
    已放置判定：环心 16x16 内有同色实心块（area≥RING_CORE_AREA）→ 剔除。
    返回按 x 排序的未放置环 [(cx, cy, r_est)]（bbox 中心，抗局部缺损）。"""
    blobs = img.find_blobs(LAB_TH[key], area_threshold=RING_AREA_MIN,
                           merge=True, margin=RING_MERGE_MARGIN)
    rings = []
    for b in blobs:
        r = max(b.w(), b.h()) / 2
        ar = b.w() / max(b.h(), 1)
        if not (RING_R_MIN <= r <= RING_R_MAX):
            continue
        if not (0.72 <= ar <= 1.38):
            continue
        cx, cy = b.x() + b.w() // 2, b.y() + b.h() // 2
        core = img.find_blobs(LAB_TH[key], area_threshold=RING_CORE_AREA,
                              roi=(max(cx - 8, 0), max(cy - 8, 0), 16, 16),
                              merge=True)
        if core:                     # 环心有同色实心块 = 已放置
            continue
        rings.append((cx, cy, r))
    rings.sort(key=lambda t: t[0])
    return rings


def find_color_loose(img, key, area=RING_AREA_MIN):
    """Loose colored target for ring stage: biggest blob of the color, no
    circularity/shape filter. A fast-moving dashed ring blurs into an arc or
    a solid patch, so find_color()'s shape gate rejects it; centroid is enough."""
    blobs = img.find_blobs(LAB_TH[key], area_threshold=area, merge=True,
                           margin=RING_MERGE_MARGIN)
    best = None
    for b in blobs:
        if best is None or b.pixels() > best.pixels():
            best = b
    if best is None:
        return None
    return best.cx(), best.cy(), best.w(), best.h(), best


def draw_debug(img, slots, order, dx, dy, deg, aligned, tx_rect=None,
               tx_color='?', state=8):
    for i, sx in enumerate(SLOT_X):
        img.draw_line(sx, 40, sx, 200, color=(0, 255, 255), thickness=1)
    for i, (key, cx, cy, blob) in slots.items():
        img.draw_rectangle(blob.rect(), color=(0, 255, 0), thickness=2)
        img.draw_string(blob.x(), blob.y() - 14, key, color=(255, 255, 255), scale=1.5)
        if i == GRAB_SLOT:
            img.draw_rectangle(blob.rect(), color=(255, 0, 255), thickness=2)
    # TX box: the exact target reported in the $P frame (no more split
    # between what is drawn and what is transmitted).
    if tx_rect is not None:
        img.draw_rectangle(tx_rect, color=(255, 255, 0), thickness=3)
        img.draw_string(tx_rect[0], max(tx_rect[1] - 14, 0), "TX" + tx_color,
                        color=(255, 255, 0), scale=1.5)
    img.draw_cross(GRAB_X, GRAB_Y, color=(255, 0, 0), size=12, thickness=2)
    img.draw_string(4, 4, "ORDER:" + order, color=(0, 255, 0), scale=1.5)
    img.draw_string(4, 26, "dx:%d dy:%d deg:%.1f" % (dx, dy, deg),
                    color=(255, 0, 0), scale=1.5)
    img.draw_string(4, 62, "TX:%s st:%d" % (tx_color, state),
                    color=(255, 255, 0), scale=1.5)
    if aligned:
        img.draw_string(4, 48, "ALIGNED - GRAB!", color=(0, 255, 0), scale=2)


def send(phase, color, dx, dy, deg_x100, aligned, state):
    """V3 状态上报：$P,<session>,<phase>,<color>,<dx>,<dy>,<deg_x100>,<aligned>,<state>"""
    if not SESSION:
        return   # 未收到 PHASE 前不发旧控制帧
    uart.write(("$P,%d,%d,%s,%d,%d,%d,%d,%d\n"
                % (SESSION, phase, color, dx, dy, deg_x100, 1 if aligned else 0, state)).encode())


rx_buf = ""

# ---- V3 任务状态 ----
# AUTO_RUN 时上电即置为自动识别态，无需等 F407 发 $PHASE；真 PHASE 到来后按正常逻辑接管。
SESSION = AUTO_SESSION if AUTO_RUN else 0   # 当前会话（0=未激活，不发 P）
PHASE = AUTO_PHASE if AUTO_RUN else 0        # 当前阶段 1~6
TARGET = '?'         # 放料目标颜色 R/G/B，取料为 ?
ACTIVE = AUTO_RUN    # 是否处于识别上报状态（STOP 置 False，不清会话/排除）
taken = set()        # 已取走的颜色（取料阶段排除用）
locked_color = None  # 当前锁定目标颜色（对准期间不跳目标）
align_cnt = 0        # 连续对准帧计数

# 第二块（中间块）轨迹跟踪状态；真正 $PHASE 到来后自动让位给任务模式
MIDDLE_TRACK   = AUTO_RUN
mid_episode    = None    # 当前可见物块的轨迹 {"frames","votes","cx","cy","last_ms","counted"}
mid_blocks_seen = 0      # 已经确认的真实物块经过次数
mid_locked     = False   # 是否已锁定第二块
mid_color      = '?'     # 第二块颜色（投票结果）
mid_align_cnt  = 0       # 第二块对准连续帧
# TX target: exactly what is being sent in the $P frame. Drawn on screen so
# the picture and the transmitted data are never out of sync.
_tx_rect = None          # (x, y, w, h) of the reported target
_tx_color = '?'          # color char actually reported to F407
_ring_dbg_last = 0      # ring-stage diagnostic throttle
_ring_start_ms = 0      # ring stage start time; ignore red for first 1s


def reset_session(session):
    """新会话：清理识别/排除/对准状态；同会话重复 PHASE 不得调用。"""
    global SESSION, PHASE, TARGET, ACTIVE, taken, locked_color, align_cnt
    global MIDDLE_TRACK, mid_episode, mid_blocks_seen, mid_locked, mid_color, mid_align_cnt
    SESSION = session
    PHASE = 0
    TARGET = '?'
    ACTIVE = False
    taken.clear()
    locked_color = None
    align_cnt = 0
    MIDDLE_TRACK = False   # 真任务会话来了，退出上电第二块调试模式
    mid_episode = None
    mid_blocks_seen = 0
    mid_locked = False
    mid_color = '?'
    mid_align_cnt = 0
    print(">>> 物块板新会话 session=%d，状态已清零" % session)


def handle_rx():
    """接收 V3 $PHASE,<session>,<phase>,<target> 与 $STOP；兼容旧指令忽略。"""
    global rx_buf, SESSION, PHASE, TARGET, ACTIVE, taken, locked_color, align_cnt
    global MIDDLE_TRACK, _ring_start_ms
    try:
        data = uart.read()
    except Exception:
        return
    if not data:
        return
    rx_buf += data.decode("utf-8", "ignore")
    while "\n" in rx_buf:
        line, rx_buf = rx_buf.split("\n", 1)
        line = line.strip()
        if line.startswith("$PHASE,"):
            # $PHASE,<session>,<phase>,<target>
            parts = line.split(",")
            if len(parts) != 4:
                continue
            try:
                sid = int(parts[1]) & 0xFFFFFFFF
                ph = int(parts[2])
                tg = parts[3].upper()
            except ValueError:
                continue
            if sid == 0 or not (1 <= ph <= 6) or (tg != '?' and tg not in "RGB"):
                continue
            if sid != SESSION:
                reset_session(sid)
            # 同会话、同 phase、同 target 重复 → 幂等，不清对准/排除
            if ph != PHASE or tg != TARGET:
                # 上一取料阶段已对准的颜色，推进到下一阶段时标记为已取走
                if locked_color is not None and 1 <= PHASE <= 3:
                    taken.add(locked_color)
                align_cnt = 0
                locked_color = None
                PHASE = ph
                TARGET = tg
            ACTIVE = True
            MIDDLE_TRACK = False   # 上位机正式接管，退出上电第二块跟踪
            if ph >= 4:
                _ring_start_ms = time.ticks_ms()   # grace period: let pickup block leave
            try:
                with open(MID_LOG_PATH, "a") as f:
                    f.write("%d PHASE_RX sid=%d ph=%d tg=%s mid=%d\n"
                            % (time.ticks_ms(), SESSION, PHASE, TARGET,
                               1 if MIDDLE_TRACK else 0))
            except Exception:
                pass
            print(">>> PHASE session=%d phase=%d target=%s" % (SESSION, PHASE, TARGET))
        elif line == "$STOP":
            # Ignore STOP for output: keep detecting/reporting so the red
            # ring is still seen after the pickup stage. Only the underlying
            # session state is kept; STOP no longer freezes the loop.
            print(">>> STOP ignored - keep detecting for red ring")


def pick_block(img):
    """取料 1~3：在未被取走的物块中选最靠右的。返回 (cx, cy, key, blob) 或 None。"""
    best = None
    for key in "RGB":
        if key in taken:
            continue
        r = find_color(img, key)
        if r is None:
            continue
        cx, cy, w, h, blob = r
        if best is None or cx > best[0]:
            best = (cx, cy, key, blob)
    return best


def mid_log(tag, r, state):
    """把第二块跟踪状态落盘到 SD 卡（失败不影响主流程）。"""
    global _mid_log_last
    if not MID_LOG_ENABLE:
        return
    now = time.ticks_ms()
    if tag != "event" and time.ticks_diff(now, _mid_log_last) < MID_LOG_MS:
        return
    _mid_log_last = now
    if r is None:
        key, cx, cy = '?', -1, -1
    else:
        cx, cy, key = r[0], r[1], r[2]
    ep = mid_episode
    epf = ep['frames'] if ep is not None else 0
    votes = ""
    if ep is not None:
        votes = "".join("%s%d " % (k, ep['votes'].get(k, 0)) for k in "RGB" if ep['votes'].get(k, 0))
    try:
        with open(MID_LOG_PATH, "a") as f:
            f.write("%d %s seen=%d lock=%d color=%s raw=%s cx=%d cy=%d epf=%d align=%d state=%d votes=[%s]\n"
                    % (now, tag, mid_blocks_seen, 1 if mid_locked else 0,
                       mid_color, key, cx, cy, epf, mid_align_cnt, state, votes))
    except Exception:
        pass


def mid_majority(votes):
    """颜色投票去抖：一帧识别错色不影响最终颜色。"""
    best, best_n = '?', -1
    for key in "RGB":
        n = votes.get(key, 0)
        if n > best_n:
            best, best_n = key, n
    return best


def mid_maybe_count(ep):
    """一段连续轨迹够长才计为一次真实经过；短闪直接丢弃。"""
    global mid_blocks_seen, mid_locked, mid_color
    if ep is None or ep['counted']:
        return
    need = MID_SECOND_MIN_FRAMES if ep.get('backtrack') else MID_MIN_FRAMES
    if ep['frames'] < need:
        return
    if mid_locked:
        return   # 已锁定第二块：后续经过不再计数，避免 seen=3 把自己解锁
    ep['counted'] = True
    mid_blocks_seen += 1
    if mid_blocks_seen == MID_TARGET_NO:
        mid_locked = True
        mid_color = mid_majority(ep['votes'])
        print(">>> MID 锁定第 %d 块 color=%s frames=%d"
              % (mid_blocks_seen, mid_color, ep['frames']))
        mid_log("event", None, 0)   # 锁定事件立即落盘


def mid_update(img):
    """上电第二块跟踪：返回 (color,dx,dy,deg_x100,aligned,state)。"""
    global mid_episode, mid_locked, mid_color, mid_align_cnt
    global _tx_rect, _tx_color
    now = time.ticks_ms()
    # After locking the 2nd block, track THAT COLOR directly. find_rightmost_block
    # always picks the rightmost blob of any color, so a red block entering on
    # the right used to steal the target and the locked blue block (visible in
    # frame) was reported as lost (raw=? state=8) -> car never stopped.
    if mid_locked and mid_color != '?':
        blk = find_color(img, mid_color)
        r = (blk[0], blk[1], blk[2], blk[4]) if blk is not None else None
    else:
        r = find_rightmost_block(img)

    if r is not None:
        cx, cy, key, blob = r
        # 物块持续从画面左侧进入、向右移动出画，cx 单调递增；
        # 只有「大幅回退」才说明上一块出画、新块从左侧重新进入。
        # 不能用 abs(cx-上帧) 判新块：120mm/s 下同一块每帧就前进 20~30px，
        # 而两块之间回退约 150px（293→144），用单向回退判据正好分开。
        # After locking the 2nd block, freeze the target: a later block
        # entering from the left must NOT backtrack-steal the locked one.
        # New block detection: either a big cx retreat (same color) OR a
        # color change with a small retreat. The latter matters when block A
        # exits at cx~297 and block B enters at cx~278 (only 19px retreat):
        # with the old 80px threshold B was counted as A's continuation and
        # the following red block got mistaken for the 2nd block.
        ep_votes = mid_episode['votes'] if mid_episode is not None else {}
        ep_color = max(ep_votes, key=ep_votes.get) if ep_votes else '?'
        color_changed = (mid_episode is not None and ep_color != '?' and
                         key != ep_color)
        backtrack = (not mid_locked and mid_episode is not None and
                     (cx < mid_episode['cx'] - MID_SAME_PX or
                      (color_changed and cx < mid_episode['cx'] - 10)))
        expired = (mid_episode is None or
                   time.ticks_diff(now, mid_episode['last_ms']) > MID_MAX_GAP_MS or
                   backtrack)
        if expired:
            mid_episode = {'frames': 0, 'votes': {}, 'cx': cx, 'cy': cy,
                           'last_ms': now, 'counted': False, 'backtrack': backtrack}
        ep = mid_episode
        if ep['frames'] == 0:
            ep['cx'], ep['cy'] = cx, cy
        else:
            ep['cx'] = ep['cx'] * 0.7 + cx * 0.3
            ep['cy'] = ep['cy'] * 0.7 + cy * 0.3
        ep['last_ms'] = now
        ep['frames'] += 1
        ep['votes'][key] = ep['votes'].get(key, 0) + 1
        mid_maybe_count(ep)
    else:
        if mid_episode is not None and time.ticks_diff(now, mid_episode['last_ms']) > MID_MAX_GAP_MS:
            # 第二块没对准就出画了：重新武装，下一块再当第二块，避免锁死在错目标上
            if mid_locked and mid_align_cnt < MID_HOLD_N:
                mid_locked = False
                mid_blocks_seen = MID_TARGET_NO - 1
                mid_color = '?'
                mid_align_cnt = 0
            mid_episode = None

    if not mid_locked or mid_episode is None:
        mid_align_cnt = 0
        _tx_rect = None
        _tx_color = '?'
        mid_log("idle", r, 8)
        return '?', 0, 0, 0, False, 8

    ep = mid_episode
    voted = mid_majority(ep['votes'])
    if mid_color == '?':
        mid_color = voted
    color = mid_color
    dx = int(ep['cx'] - GRAB_X)
    dy = int(ep['cy'] - GRAB_Y)
    deg = math.degrees(math.atan(dx / F_PX))
    deg_x100 = int(deg * 100)
    # 120mm/s 直行时物块约 200ms 就掠过画面，要求“停在中心 ±6/±8 连续 3 帧”
    # 在物理上不可能满足（日志实测 cx 每帧跳 40~50px）。改为横向进入中心带
    # 即视为到达车正前方，单帧确认，否则 F407 永远收不到 state=2。
    on = (abs(dx) <= MID_CROSS_BAND)
    if on:
        mid_align_cnt += 1
        state = 2          # 立即上报；F407 收到即停车，物块此时正在中心
    else:
        mid_align_cnt = 0
        state = 1 if r is not None else 8
    dy = -dy      # 6号电机方向反，沿用 V3 约定
    if r is not None:
        _tx_rect = r[3].rect()
        _tx_color = color
    else:
        _tx_rect = None
        _tx_color = '?'
    mid_log("event" if state == 2 else "track", r, state)
    return color, dx, dy, deg_x100, (state == 2), state


def main():
    # ★ locked_color / align_cnt 在本函数里会被赋值，必须声明 global，
    #   否则 Python 把它们当局部变量：AUTO_RUN 一进取料分支，
    #   第一帧读 locked_color 就抛 NameError，程序直接退出、屏幕不亮。
    global locked_color, align_cnt
    global _tx_rect, _tx_color, _ring_dbg_last, _ring_start_ms
    init()
    last_send = 0
    clock = time.clock()
    while True:
        os.exitpoint()
        clock.tick()
        handle_rx()

        if not SESSION or not ACTIVE:
            # 待命/STOP：不识别、不发旧控制帧，但仍采图显示——上电就能看到画面，不再黑屏
            if DEBUG_MODE:
                img = sensor.snapshot(chn=CAM_CHN_ID_0).copy()
                save_frame(img)   # ★存原始帧（画框前），待命时也能留图
                d_order, d_slots = detect(img)
                draw_debug(img, d_slots, d_order, 0, 0, 0.0, False)
                Display.show_image(img)
            time.sleep_ms(5)
            continue

        img = sensor.snapshot(chn=CAM_CHN_ID_0).copy()
        save_frame(img)           # ★存原始帧（画框前），颜色真实便于分析蓝色
        dx = dy = deg_x100 = 0
        deg = 0.0
        color = '?'
        state = 8
        on_target = False

        if MIDDLE_TRACK:
            # ---- 上电调试：只上报第二块（中间块），第一块仅用于计数 ----
            color, dx, dy, deg_x100, aligned, state = mid_update(img)
            deg = deg_x100 / 100.0
            on_target = (state == 1 or state == 2)
        else:
            if PHASE <= 3:
                # ---- 取料：找最靠右的未取物块；锁定后不跳色 ----
                r = pick_block(img)
                if r is not None:
                    cx, cy, key, blob = r
                    if locked_color is not None and key != locked_color:
                        r = None   # 目标短暂丢失，优先等原目标回来，不换色冒充对准
                if r is not None:
                    cx, cy, key, blob = r
                    if locked_color is None:
                        locked_color = key
                    color = key
                    _tx_rect = blob.rect()
                    _tx_color = key
                    dx = int(cx - GRAB_X)
                    dy = int(cy - GRAB_Y)
                    deg = math.degrees(math.atan(dx / F_PX))
                    deg_x100 = int(deg * 100)
                    on_target = (abs(deg_x100) <= 300 and abs(dx) <= 6 and abs(dy) <= 8)
            else:
                # ---- 放料：按 TARGET 颜色找环（颜色即放料点身份）----
                # 兼容：环若画得细/断续导致 find_rings 找不到，就回退找同色实心块，
                # 红色物块 == 红色圆环，位置一样当放置点上报。
                if TARGET in "RGB":
                    rings = find_rings(img, TARGET)
                    # Grace period after switching to ring mode: ignore red
                    # for 1s so the pickup block in front of the camera is not
                    # mistaken for the drop ring while the car drives away.
                    ring_ready = time.ticks_diff(time.ticks_ms(), _ring_start_ms) >= 1000
                    if rings and ring_ready:
                        rx, ry, r_est = rings[-1]   # 最右的未放置环
                        _tx_rect = (int(rx - r_est), int(ry - r_est),
                                    int(r_est * 2), int(r_est * 2))
                        _tx_color = TARGET
                        color = TARGET
                        dx = int(rx - GRAB_X)
                        dy = int(ry - GRAB_Y)
                        deg = math.degrees(math.atan(dx / F_PX))
                        deg_x100 = int(deg * 100)
                        on_target = (abs(deg_x100) <= 2500 and abs(dx) <= 60 and abs(dy) <= 30)
                    else:
                        # fallback: any red target (dashed ring blurred into a
                        # patch at speed) is valid; use its centroid as center.
                        blk = find_color_loose(img, TARGET) if ring_ready else None
                        if blk is not None:
                            rx, ry = blk[0], blk[1]
                            _tx_rect = blk[4].rect()
                            _tx_color = TARGET
                            color = TARGET
                            dx = int(rx - GRAB_X)
                            dy = int(ry - GRAB_Y)
                            deg = math.degrees(math.atan(dx / F_PX))
                            deg_x100 = int(deg * 100)
                            on_target = (abs(deg_x100) <= 2500 and abs(dx) <= 60 and abs(dy) <= 30)

            _ring_dbg_ms = time.ticks_ms()
            # Log every frame while a red target is visible (short flash at
            # 360mm/s); throttle only when nothing is found.
            if PHASE >= 4 and (color == TARGET or
                               time.ticks_diff(_ring_dbg_ms, _ring_dbg_last) >= 500):
                _ring_dbg_last = _ring_dbg_ms
                try:
                    with open(MID_LOG_PATH, "a") as f:
                        f.write("%d RING rings=%d color=%s dx=%d dy=%d deg=%d on=%d\n"
                                % (_ring_dbg_ms, len(rings) if TARGET in "RGB" else -1, color, dx, dy,
                                   deg_x100, 1 if on_target else 0))
                except Exception:
                    pass
            # ★ 6号龙门架电机转向与 dy 约定相反：上报前统一取反（对准判定已在取反前按原始量算）
            dy = -dy

            # ---- 对准计数：ring stage stops on sight (no position gate) ----
            if PHASE >= 4:
                # Red ring flashes by at 360mm/s; stop as soon as it is seen.
                on_target = (color == TARGET)
                hold_n = 1
            else:
                hold_n = ALIGN_HOLD_N
            if on_target:
                align_cnt += 1
                if align_cnt >= hold_n:
                    state = 2       # 已对准
                else:
                    state = 1       # 跟踪中
            else:
                align_cnt = 0
                state = 8           # 丢失
                color = '?'
                _tx_rect = None
                _tx_color = '?'
                dx = dy = deg_x100 = 0
            aligned = (state == 2)

        # 取料对准且尚未被取走时，记录本阶段锁定的颜色（下一 PHASE 到达后由 handle_rx 清 locked_color，
        # 这里把它加入 taken 的时刻放在 PHASE 推进时，见 handle_rx 中 PHASE 变化分支）
        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) >= SEND_MS:
            send(PHASE, color, dx, dy, deg_x100, aligned, state)
            last_send = now

        if DEBUG_MODE:
            order, slots = detect(img)   # detect 返回 (order, slots)，order 已是 str
            draw_debug(img, slots, order, dx, dy, deg, aligned,
                       _tx_rect, _tx_color, state)
            if MIDDLE_TRACK:
                img.draw_string(4, 70, "MID seen:%d lock:%d"
                                % (mid_blocks_seen, 1 if mid_locked else 0),
                                color=(255, 255, 0), scale=1.5)
            Display.show_image(img)
        print("fps:%.1f ph:%d mid:%d lock:%d target:%s color:%s dx:%d dy:%d deg:%d aligned:%d state:%d taken:%s"
              % (clock.fps(), PHASE, mid_blocks_seen, 1 if mid_locked else 0,
                 TARGET, color, dx, dy, deg_x100, 1 if aligned else 0, state,
                 "".join(sorted(taken))))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    finally:
        if sensor:
            sensor.stop()
        MediaManager.deinit()
