# -*- coding: utf-8 -*-
# ============ 第二块 K230：物块颜色识别 + 抓取对位（俯视爪夹上方） ============
# 功能：停车后识别抓取区 3 个圆柱色块（红/黄/蓝），输出
#   1. 左/中/右工位的颜色顺序（放料顺序依据）
#   2. 目标工位色块相对机械爪基准点的像素偏差 + 偏角（度）
#   3. 对位判定：|偏角|<=ALIGN_TOL_DEG 且 |dy|<=DY_TOL_PX 连续 N 帧
#      → aligned=1 并发一次 GRAB_OK 事件（电控收到才下放爪夹）
# 串口协议（对位模式=连续流式上报，每帧节流 ~20ms）：
#   $BLOCKS,<order>,<dx>,<dy>,<deg_x100>,<aligned>,<state>\n
#     order   = 左中右颜色，如 RGB；? 表示该工位未识别到
#     dx,dy   = 目标色块相对爪基准点的像素偏差（320x240 计算坐标系，与 F407 增益同量纲）
#     deg_x100 = 水平偏角×100（atan(dx/F_PX)，正=物块在画面右侧）
#     aligned = 1=已对准（可下放爪夹） 0=未对准
#     state   = 0 找到目标物块 / 8 画面无目标（★2026-12-01 起不再要求三块齐全）
#   目标选择：画面只有一个物块就直接对准；多个则对准最靠右的那个（不再按工位归属）
#   ★显示/计算分离：sensor 通道0=640x480 整屏显示，通道1=320x240 硬件缩放做检测，
#     检测参数保持 320 系（F407 的 dx/dy 增益也是按 320 系标定，避免超调摇摆）。
#   接收指令：$SLOT,<0/1/2>\n  旧工位指令（默认抓取模式不再使用，保留兼容）
# =============================================================

# ---- 用户可调参数 ----
DEBUG_MODE   = True
GRAB_SLOT    = 1        # 抓取目标工位：0=左 1=中 2=右（仅 TARGET_COLOR=None 时生效）
RING_MODE    = False    # 放料圆环模式（$MODE,RING 进入 / $MODE,BLOCK 退出）
TARGET_COLOR = None     # 颜色目标模式："R"/"G"/"B"=按颜色锁定（电控 $TARGET,<色> 下发，
                        # 从右往左逐个抓时用它，块不在家/残缺/出画都跟得住）；None=按工位（可被 $SLOT 指令切换）
# ★2026-12-01 二次优化：显示走通道0 640x480 全屏，检测走通道1 320x240（硬件下采样）。
#   下列检测参数全部按【320x240 计算坐标系】标定，与 F407 的 dx/dy 增益同量纲；
#   上一版直接把 320 系 dx/dy 翻倍到 640 系，导致车速/龙门架脉冲翻倍、来回超调摇摆。
SLOT_X       = [85, 160, 235]  # 三个工位中心 x（320x240，app.py 实拍值）
SLOT_TOL     = 40       # 色块质心距工位中心的最大距离（320x240）
AREA_MIN     = 2500     # 最小色块面积(px^2)（320x240）
STABLE_N     = 3        # 色序稳定 N 帧才上报（对位偏差不受此限制，连续发）

# ---- 对位参数（★上车标定）----
F_PX          = 260.0   # 焦距(px)：物块横向偏移 dx 像素 → 偏角=atan(dx/F_PX)。
                         # 按 320x240 标定（app.py 实拍值），与 F407 增益同量纲。
                         # 标定：把物块摆在已知横向偏移 L(cm) 处、相机高 H(cm)，
                         # 理论偏角=degrees(atan(L/H))，反推 F_PX=dx/tan(角)
ALIGN_TOL_DEG = 3.0     # 水平偏角容差（度）：|deg|<=此值算对准
DY_TOL_PX     = 8       # 纵向容差(px)，320 系（原 640 系 15÷2）
ALIGN_HOLD_N  = 3       # 对准条件连续 N 帧成立才置 aligned=1（防边界抖动）
SEND_MS       = 20      # 流式上报节流(ms)
PRINT_MS      = 500     # 控制台打印节流(ms)：逐帧 print 在低帧率下额外拖慢

# ---- 调试日志（写 SD 卡，断电后可读；出问题先看 /sdcard/block_debug.log）----
LOG_PATH      = "/sdcard/block_debug.log"
LOG_ENABLED   = True
LOG_MS        = 1000    # 状态日志节流(ms)
FRAME_WARN_MS = 300     # 单帧耗时超过此值记 slow-frame 告警

# ---- 放料圆环模式（$MODE,RING 进入，$TARGET,<色> 选环）----
# 图纸上 3 个固定【彩色】虚线多层圆环 = 放置点：红环放红块、黄环放黄块、
# 蓝环放蓝块——颜色即身份，电控用 $TARGET,<R/Y/B> 指定当前要放的环。
# 已放的环（环心叠了同色实心块）自动剔除。放置容差比抓取紧：
RING_ALIGN_TOL_DEG = 2.0
RING_DY_TOL_PX     = 5
RING_HOLD_N        = 4
RING_AREA_MIN      = 300    # 环带合并后面积下限（320x240）
RING_MERGE_MARGIN  = 9      # 虚线段合并距离（320x240）
RING_R_MIN, RING_R_MAX = 18, 50   # 环外接圆半径范围(px)（320x240）
RING_CORE_AREA     = 80     # 环心 16x16 内同色面积 ≥ 此值 = 已放置（320x240）
HELD_BLOCK_XY = (160, 158)  # 爪上拎着物块的画面位置（320x240）

# LAB 阈值 (l_lo,l_hi,a_lo,a_hi,b_lo,b_hi) —— CanMV K230 是 LAB 空间
# ★ 2026-11-25 按实拍图重标（来自 app.py，已实拍验证）：
#   红 a 主判据(阴影红块 a=21)；绿 a 强负(亮绿块 L 高达 73，旧上限 70 卡死)；
#   蓝 b 主判据(实拍蓝环 a≈0，旧 a>=15 漏检) —— 这就是蓝色放下去认不出的根因。
# ★ 换真机后仍务必用现场光照复核（方法见 README）
LAB_TH = {
    "R": [(20, 95, 12, 70, -15, 55)],     # 红
    "G": [(20, 95, -70, -20, -10, 60)],   # 绿
    "B": [(20, 95, -20, 45, -70, -15)],   # 蓝（b 强负为主判据，a 放宽）
}
# 实心块中心命中判据（排除空心环带误报，app.py 实拍验证：实心块≈400、环带≈0）
# 注意与上面的环心判据 RING_CORE_AREA 区分，这里用独立名字 BLOCK_CORE_AREA
BLOCK_CORE_ROI_HALF = 8    # 320 系 16x16 窗（app.py 实拍验证值）
BLOCK_CORE_AREA     = 300  # 中心命中面积阈值仍是 320 系实拍值（实心块≈400）
W, H = 640, 480       # 显示分辨率（通道0，全屏）
CW, CH = 320, 240     # 检测分辨率（通道1，硬件下采样，几乎不占 CPU）
GRAB_X, GRAB_Y = 160, 120  # 机械爪基准点（320 系，等效 640 系的 320,240）

UART_ID, UART_BAUD = 1, 115200   # ★K230 物块板用 UART1（IO9=TX / IO10=RX）

import time, math
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *
import image, os

sensor = None
uart = None
USE_DUAL_CHN = True   # 双通道可用；init 里配不起来会自动改 False，走 mean_pooled 降级
os.exitpoint(os.EXITPOINT_ENABLE)


def log(msg):
    """追加一行到 /sdcard/block_debug.log，失败静默（绝不因日志影响识别）。"""
    if not LOG_ENABLED:
        return
    try:
        with open(LOG_PATH, "a") as f:
            f.write("%d %s\n" % (time.ticks_ms(), msg))
    except Exception:
        pass


def init():
    global sensor, uart
    log("BOOT: init start, W/H=%dx%d CW/CH=%dx%d" % (W, H, CW, CH))
    fpioa = FPIOA()
    fpioa.set_function(9, FPIOA.UART1_TXD)   # ★UART1 TX → IO9
    fpioa.set_function(10, FPIOA.UART1_RXD)  # ★UART1 RX → IO10
    uart = UART(UART_ID, UART_BAUD)
    log("BOOT: UART%d @%d ok" % (UART_ID, UART_BAUD))
    sensor = Sensor(width=W, height=H)
    sensor.reset()
    log("BOOT: sensor.reset ok")
    # ★双通道：通道0 给屏幕（640x480 全屏），通道1 给算法（320x240 硬件缩放）。
    #   两个通道由 ISP 同时输出，尺寸小的一路不吃 CPU —— 这是提帧率的关键。
    sensor.set_framesize(width=W, height=H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    log("BOOT: chn0 %dx%d RGB565 ok" % (W, H))
    try:
        sensor.set_framesize(width=CW, height=CH, chn=CAM_CHN_ID_1)
        sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)
        log("BOOT: chn1 %dx%d RGB565 ok" % (CW, CH))
    except Exception as e:
        # ★兼容降级：通道1 配不起来 → 仍用通道0 出图，检测时用 mean_pooled(2,2)
        #   软件降采样到 320x240（检测参数保持 320 系不变）。
        log("BOOT: chn1 FAILED %r -> fallback mean_pooled on chn0" % (e,))
        global USE_DUAL_CHN
        USE_DUAL_CHN = False
    # ★固件兼容：部分 K230 固件的 Sensor 没有这些手动设置方法，缺则跳过用默认。
    try:
        sensor.set_auto_exposure(False, exposure_us=20000)  # 固定曝光
    except Exception as e:
        log("BOOT: no set_auto_exposure (%r), use default" % (e,))
    try:
        sensor.set_auto_gain(False, gain_db=8)
    except Exception as e:
        log("BOOT: no set_auto_gain (%r), use default" % (e,))
    try:
        sensor.set_auto_wb(False, rgb_gain_db=(60, 60, 60))  # ★ 关自动白平衡，颜色才稳
    except Exception as e:
        log("BOOT: no set_auto_wb (%r), use default" % (e,))
    if DEBUG_MODE:
        Display.init(Display.ST7701, width=640, height=480, to_ide=True)
    MediaManager.init()
    sensor.run()
    log("BOOT: sensor.run ok, entering main loop")


def find_color(img, key):
    """按 LAB 阈值找最大色块（圆形物块），返回 (cx, cy, w, h, blob) 或 None
    ★ 来自 app.py 实拍验证（2026-11-25）三处修正：
      1) margin 20→6：环带虚弧闭运算会焊成大 blob 误报块（实测 area 虚高 3.8 倍）；
         margin=6 只焊高光裂缝，不焊虚线缺口
      2) 中心命中判据：blob 中心 16x16 窗内同色像素 >= BLOCK_CORE_AREA 才算实心块，
         空心环带中心命中≈0（实测实心块≈400，环带≈0）
      3) 圆形度放宽 0.7~1.6（侧视圆柱扁宽）"""
    blobs = img.find_blobs(LAB_TH[key], area_threshold=AREA_MIN, merge=True, margin=6)
    best = None
    for b in blobs:
        ar = b.w() / max(b.h(), 1)
        if not (0.7 <= ar <= 1.6):
            continue
        x0 = max(b.cx() - BLOCK_CORE_ROI_HALF, 0)
        y0 = max(b.cy() - BLOCK_CORE_ROI_HALF, 0)
        core = img.find_blobs(LAB_TH[key], area_threshold=BLOCK_CORE_AREA,
                              roi=(x0, y0,
                                   min(BLOCK_CORE_ROI_HALF * 2, img.width() - x0),
                                   min(BLOCK_CORE_ROI_HALF * 2, img.height() - y0)),
                              merge=True)
        if not core:
            continue
        if best is None or b.pixels() > best.pixels():
            best = b
    if best is None:
        return None
    return best.cx(), best.cy(), best.w(), best.h(), best


def find_rightmost_block(img, exclude_x=None):
    """★物块优先选取：画面里只出现一个就直接对准；出现多个则对准最靠右的那个。
    三色都找（R/G/B 顺序随机），谁的 cx 最大取谁。
    exclude_x: 已抓取过的物块 x 列表，按 x 邻近排除（可选，逐个抓时用）。
    返回 (cx, cy, color, blob) 或 None"""
    if exclude_x is None:
        exclude_x = []
    best = None
    for key in "RGB":
        r = find_color(img, key)
        if r is None:
            continue
        cx, cy, w, h, blob = r
        if any(abs(cx - tx) < 60 for tx in exclude_x):
            continue
        if best is None or cx > best[0]:
            best = (cx, cy, key, blob)
    return best


def find_all_blocks(img):
    """★一次扫描三色，同时给出 order / 工位表 / 最右目标。
    旧写法 detect() + find_rightmost_block() 每帧把 find_blobs 跑两遍（6 次全图），
    是掉帧主因；默认抓取模式改用本函数，三色各扫一遍即可。"""
    slots = {}
    best = None
    for key in "RGB":
        r = find_color(img, key)
        if r is None:
            continue
        cx, cy, w, h, blob = r
        if best is None or cx > best[0]:
            best = (cx, cy, key, blob)
        dists = [abs(cx - sx) for sx in SLOT_X]
        i = min(range(3), key=lambda k: dists[k])
        if dists[i] <= SLOT_TOL and i not in slots:
            slots[i] = (key, cx, cy, blob)
    order = "".join(slots.get(i, ("?", 0, 0))[0] for i in range(3))
    return order, slots, best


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
    order = "".join(slots.get(i, ("?", 0, 0))[0] for i in range(3))
    return order, slots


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


def draw_debug(img_show, slots, order, dx, dy, deg, aligned, target_blob=None, fps=0.0):
    """把 320x240 检测结果画到 640x480 显示图上（所有坐标 ×2）。"""
    s = W // CW

    def rect2(blob):
        x, y, w, h = blob.rect()
        return (x * s, y * s, w * s, h * s)

    for sx in SLOT_X:
        img_show.draw_line(sx * s, 40 * s, sx * s, 200 * s,
                           color=(0, 255, 255), thickness=1)
    for i, (key, cx, cy, blob) in slots.items():
        img_show.draw_rectangle(rect2(blob), color=(0, 255, 0), thickness=2)
        img_show.draw_string(blob.x() * s, blob.y() * s - 20, key,
                             color=(255, 255, 255), scale=2)
    if target_blob is not None:
        img_show.draw_rectangle(rect2(target_blob), color=(255, 0, 255), thickness=3)
    img_show.draw_cross(GRAB_X * s, GRAB_Y * s, color=(255, 0, 0), size=14, thickness=2)
    img_show.draw_string(4, 4, "ORDER:" + order, color=(0, 255, 0), scale=2)
    img_show.draw_string(4, 32, "dx:%d dy:%d deg:%.1f" % (dx, dy, deg),
                         color=(255, 0, 0), scale=2)
    img_show.draw_string(4, 60, "FPS:%.1f (320x240 calc)" % fps,
                         color=(200, 200, 200), scale=2)
    if aligned:
        img_show.draw_string(4, 88, "ALIGNED - GRAB!", color=(0, 255, 0), scale=3)


def send(order, dx, dy, deg, aligned, state):
    uart.write(("$BLOCKS,%s,%d,%d,%d,%d,%d\n"
                % (order, dx, dy, int(deg * 100), 1 if aligned else 0, state)).encode())


rx_buf = ""

def handle_rx():
    """接收 $SLOT/$TARGET/$MODE 指令"""
    global rx_buf, GRAB_SLOT, TARGET_COLOR, RING_MODE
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
        if line.startswith("$SLOT,"):
            try:
                s = int(line[6:])
                if 0 <= s <= 2:
                    GRAB_SLOT = s
                    TARGET_COLOR = None      # 工位模式与颜色模式互斥
                    RING_MODE = False
                    print("SLOT ->", s)
            except ValueError:
                pass
        elif line.startswith("$TARGET,"):
            c = line[8:9].upper()
            if c in "RGB":
                TARGET_COLOR = c
                RING_MODE = False
                print("TARGET ->", c)
        elif line.startswith("$MODE,"):
            m = line[6:].upper()
            if m == "RING":
                RING_MODE = True             # 放料：目标=最右未放环，无需再选
                TARGET_COLOR = None
                print("MODE -> RING")
            elif m == "BLOCK":
                RING_MODE = False
                print("MODE -> BLOCK")


def main():
    init()
    global GRAB_SLOT
    last_order, stable_cnt, sent = "", 0, False
    align_cnt = 0
    grab_ok_sent = False
    last_send = 0
    last_print = 0
    last_log = 0
    clock = time.clock()
    log("LOOP: start, dual=%s debug=%s" % (USE_DUAL_CHN, DEBUG_MODE))
    while True:
        os.exitpoint()
        clock.tick()
        handle_rx()
        # ★通道0 只负责 640x480 全屏显示；通道1（硬件缩放到 320x240）才是检测输入
        #   ★超时保护：snapshot 偶发返回 None/卡住时记日志并跳过本帧，不让主循环死等
        t_frame = time.ticks_ms()
        try:
            img_show = sensor.snapshot(chn=CAM_CHN_ID_0) if DEBUG_MODE else None
            if USE_DUAL_CHN:
                img = sensor.snapshot(chn=CAM_CHN_ID_1)
                if img is None:
                    log("WARN: chn1 snapshot None @%d, skip frame" % t_frame)
                    time.sleep_ms(10)
                    continue
            else:
                # 降级：只有 chn0，软件 2x2 池化到 320x240（检测参数不变）
                img = img_show.mean_pooled(2, 2) if img_show is not None else None
        except Exception as e:
            log("ERROR: snapshot failed %r @%d, skip frame" % (e, t_frame))
            time.sleep_ms(20)
            continue
        dx = dy = 0
        deg = 0.0
        state = 8   # 默认 8=没找到目标；找到即置 0
        target_blob = None
        on_target = False
        slots = {}
        order = "???"
        if RING_MODE:
            # 放料模式：按 $TARGET 颜色找对应彩环（红块放红环，颜色即身份）
            if TARGET_COLOR:
                rings = find_rings(img, TARGET_COLOR)
            else:
                rings = []
            if not rings:
                state = 8   # 8 = 该颜色环不在画面/已放置
            else:
                rx, ry, _ = rings[-1]
                dx, dy = int(rx - GRAB_X), int(ry - GRAB_Y)
                deg = math.degrees(math.atan(dx / F_PX))
                on_target = (abs(deg) <= RING_ALIGN_TOL_DEG
                             and abs(dy) <= RING_DY_TOL_PX)
                state = 0
        elif TARGET_COLOR:
            # 颜色目标模式：全画面按颜色锁定，不依赖工位位置（残缺/出画边缘也跟得住）
            r = find_color(img, TARGET_COLOR)
            if r is None:
                state = 8   # 8 = 目标色不在画面
            else:
                _, cx, cy, _, _ = r
                dx, dy = int(cx - GRAB_X), int(cy - GRAB_Y)
                deg = math.degrees(math.atan(dx / F_PX))
                on_target = abs(deg) <= ALIGN_TOL_DEG and abs(dy) <= DY_TOL_PX
                state = 0
        else:
            # ★默认抓取模式：画面只有一个物块就直接对准它；多个则对准最靠右的那个。
            #   一次 find_all_blocks 同时算 order/工位/最右目标，避免重复扫两遍。
            order, slots, r = find_all_blocks(img)
            if r is None:
                state = 8   # 8 = 画面没有可识别物块
            else:
                cx, cy, key, blob = r
                dx, dy = int(cx - GRAB_X), int(cy - GRAB_Y)
                deg = math.degrees(math.atan(dx / F_PX))
                on_target = abs(deg) <= ALIGN_TOL_DEG and abs(dy) <= DY_TOL_PX
                state = 0
                target_blob = blob

        # ---- 对位判定：连续 N 帧满足才置位，失准即复位并重新武装 GRAB_OK ----
        hold_n = RING_HOLD_N if RING_MODE else ALIGN_HOLD_N
        if on_target:
            align_cnt += 1
            if align_cnt >= hold_n:
                aligned = True
                if not grab_ok_sent:
                    grab_ok_sent = True
                    print(">>> GRAB_OK：对准（dx=%d dy=%d deg=%.1f）可下放爪夹" % (dx, dy, deg))
            else:
                aligned = False
        else:
            align_cnt = 0
            aligned = False
            grab_ok_sent = False

        # ---- 色序稳定上报一次（放料顺序用）----
        if order == last_order and "?" not in order:
            stable_cnt += 1
            if stable_cnt >= STABLE_N and not sent:
                sent = True
                print("ORDER STABLE:", order)
        else:
            stable_cnt = 0
            sent = False
        last_order = order

        # ---- 流式上报（每帧节流 SEND_MS，电控边移车边看偏差）----
        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) >= SEND_MS:
            send(order, dx, dy, deg, aligned, state)
            last_send = now

        if DEBUG_MODE:
            # ★通道0 原图 640x480 整屏显示；检测结果（320 系）按 ×2 画上去
            draw_debug(img_show, slots, order, dx, dy, deg, aligned,
                       target_blob, clock.fps())
            Display.show_image(img_show)
        if time.ticks_diff(now, last_print) >= PRINT_MS:
            print("fps:%.1f order:%s dx:%d dy:%d deg:%.1f aligned:%d"
                  % (clock.fps(), order, dx, dy, deg, 1 if aligned else 0))
            last_print = now

        # ---- 诊断日志：每 LOG_MS 记一行状态；单帧超时单独告警 ----
        cost = time.ticks_diff(now, t_frame)
        if cost > FRAME_WARN_MS:
            log("SLOW frame %dms fps=%.1f" % (cost, clock.fps()))
        if time.ticks_diff(now, last_log) >= LOG_MS:
            log("fps=%.1f ch=%s state=%d order=%s dx=%d dy=%d aligned=%d "
                "blobs=%d slots=%s cost=%dms"
                % (clock.fps(), "dual" if USE_DUAL_CHN else "pool", state, order,
                   dx, dy, 1 if aligned else 0,
                   len(slots), ",".join(sorted(slots.keys())), cost))
            last_log = now


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        log("STOP: KeyboardInterrupt")
    except BaseException as e:
        # ★任何崩溃都写日志（含 traceback），方便拔卡回电脑直接看原因
        log("CRASH: %r" % (e,))
        try:
            import sys
            sys.print_exception(e)
        except Exception:
            pass
    finally:
        log("STOP: deinit")
        if sensor:
            sensor.stop()
        MediaManager.deinit()
