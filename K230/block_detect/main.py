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
#   ★单通道 320x240（2026-12-01 最终版）：采集/检测/显示都用 320x240，
#     不追求全屏（画面占屏幕左上角），帧率优先。dx/dy 与 F407 增益同为 320 系。
#   接收指令：$SLOT,<0/1/2>\n  旧工位指令（默认抓取模式不再使用，保留兼容）
# =============================================================

# ---- 用户可调参数 ----
DEBUG_MODE   = True
GRAB_SLOT    = 1        # 抓取目标工位：0=左 1=中 2=右（仅 TARGET_COLOR=None 时生效）
RING_MODE    = False    # 放料圆环模式（$MODE,RING 进入 / $MODE,BLOCK 退出）
TARGET_COLOR = None     # 颜色目标模式："R"/"G"/"B"=按颜色锁定（电控 $TARGET,<色> 下发，
                        # 从右往左逐个抓时用它，块不在家/残缺/出画都跟得住）；None=按工位（可被 $SLOT 指令切换）
# ★2026-12-01 回到单通道 320x240：采集=检测=显示都是 320x240，帧率优先。
#   参数全部按 320 系标定，与 F407 的 dx/dy 增益同量纲（无需改 F407 固件）。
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
DY_TOL_PX     = 15      # 纵向容差(px)，320 系原始值
ALIGN_HOLD_N  = 3       # 对准条件连续 N 帧成立才置 aligned=1（防边界抖动）
SEND_MS       = 20      # 流式上报节流(ms)
PRINT_MS      = 500     # 控制台打印节流(ms)：逐帧 print 在低帧率下额外拖慢

# ---- 调试日志（写 SD 卡，断电后可读；出问题先看 /sdcard/block_debug.log）----
LOG_PATH      = "/sdcard/block_debug.log"
LOG_ENABLED   = True
LOG_MS        = 500     # 状态日志节流(ms)：缩小到 0.5s，便于确认程序是否仍在跑
FRAME_WARN_MS = 300     # 单帧耗时超过此值记 slow-frame 告警

# ---- 放料圆环模式（$MODE,RING 进入，$TARGET,<色> 选环）----
# 图纸上 3 个固定【彩色】虚线多层圆环 = 放置点：红环放红块、黄环放黄块、
# 蓝环放蓝块——颜色即身份，电控用 $TARGET,<R/Y/B> 指定当前要放的环。
# 已放的环（环心叠了同色实心块）自动剔除。放置容差比抓取紧：
RING_ALIGN_TOL_DEG = 2.0
RING_DY_TOL_PX     = 10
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
W, H = 320, 240       # 采集/检测/显示分辨率（单通道，占屏幕左上角）
GRAB_X, GRAB_Y = 160, 200  # 机械爪基准点（原始 320 系标定值，画面偏下）

UART_ID, UART_BAUD = 1, 115200   # ★K230 物块板用 UART1（IO9=TX / IO10=RX）

import time, math
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *
import image, os

sensor = None
uart = None
raw_blobs = {"R": 0, "G": 0, "B": 0}   # 诊断：每色 find_blobs 原始命中数（未过圆形度）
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
    log("BOOT: init start, single-channel %dx%d" % (W, H))
    fpioa = FPIOA()
    fpioa.set_function(9, FPIOA.UART1_TXD)   # ★UART1 TX → IO9
    fpioa.set_function(10, FPIOA.UART1_RXD)  # ★UART1 RX → IO10
    uart = UART(UART_ID, UART_BAUD)
    log("BOOT: UART%d @%d ok" % (UART_ID, UART_BAUD))
    sensor = Sensor(width=W, height=H)
    sensor.reset()
    log("BOOT: sensor.reset ok")
    # ★单通道 320x240：采集=检测=显示同一路，最简单最稳，帧率优先。
    sensor.set_framesize(width=W, height=H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    log("BOOT: chn0 %dx%d RGB565 ok" % (W, H))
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
        # 物理屏 640x480，喂 320x240 图 → 占左上角 1/4（用户接受，帧率优先）
        Display.init(Display.ST7701, width=640, height=480, to_ide=True)
    MediaManager.init()
    sensor.run()
    log("BOOT: sensor.run ok, entering main loop")


def find_color(img, key):
    """按 LAB 阈值找最大色块（圆形物块），返回 (cx, cy, w, h, blob) 或 None。
    ★2026-12-01 修复：原移植版加了"中心 16x16 窗内同色像素>=300"判据，
      但 16x16=256 像素，阈值 300 永远不可能满足 → 所有 blob 被过滤 → blobs=0。
      恢复原始简单判据（面积+圆形度），仅保留 margin=6 防环带虚弧误焊。"""
    blobs = img.find_blobs(LAB_TH[key], area_threshold=AREA_MIN, merge=True, margin=6)
    raw_blobs[key] = len(blobs)   # 诊断：阈值命中数（若这里就=0 → LAB 阈值/曝光问题）
    best = None
    for b in blobs:
        ar = b.w() / max(b.h(), 1)
        if 0.7 <= ar <= 1.6 and (best is None or b.pixels() > best.pixels()):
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


def draw_debug(img, slots, order, dx, dy, deg, aligned, target_blob=None, fps=0.0):
    """320x240 原图直接画调试框，无缩放。
    ★2026-12-01 卡死修复：blob.rect() 元组传法在部分固件会阻塞；坐标可能为负。
      改用 app.py 实拍验证过的显式 x/y/w/h，所有坐标钳到 >=0，scale 用整数。"""
    def bx(v):
        return max(0, int(v))

    for sx in SLOT_X:
        img.draw_line(int(sx), 40, int(sx), 200, color=(0, 255, 255), thickness=1)
    for i, (key, cx, cy, blob) in slots.items():
        x, y, w, h = blob.x(), blob.y(), blob.w(), blob.h()
        img.draw_rectangle(bx(x), bx(y), bx(w), bx(h), color=(0, 255, 0), thickness=2)
        img.draw_string(bx(x), bx(y - 14), key, color=(255, 255, 255), scale=1)
    if target_blob is not None:
        x, y, w, h = target_blob.x(), target_blob.y(), target_blob.w(), target_blob.h()
        img.draw_rectangle(bx(x), bx(y), bx(w), bx(h), color=(255, 0, 255), thickness=2)
    img.draw_cross(GRAB_X, GRAB_Y, color=(255, 0, 0), size=12, thickness=2)
    img.draw_string(4, 4, "ORDER:" + order, color=(0, 255, 0), scale=1)
    img.draw_string(4, 20, "dx:%d dy:%d" % (dx, dy), color=(255, 0, 0), scale=1)
    img.draw_string(4, 36, "FPS:%.1f" % fps, color=(200, 200, 200), scale=1)
    if aligned:
        img.draw_string(4, 52, "ALIGNED!", color=(0, 255, 0), scale=1)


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
    trace_done = False   # 首次识别到物块时写一次逐阶段 trace，定位卡死点
    clock = time.clock()
    log("LOOP: start, single-channel %dx%d debug=%s" % (W, H, DEBUG_MODE))
    while True:
        os.exitpoint()
        clock.tick()
        handle_rx()
        # ★单通道 320x240：同一张图既检测又显示
        #   ★超时保护：snapshot 偶发返回 None/卡住时记日志并跳过本帧，不让主循环死等
        t_frame = time.ticks_ms()
        try:
            # ★必须 .copy()：snapshot 返回 sensor 内部环形缓冲的引用，下一帧采集会覆写它。
            #   在它上面画框再 show_image 会画面冻结（实测卡第一帧）；copy 出独立图像才稳。
            img = sensor.snapshot(chn=CAM_CHN_ID_0).copy()
            if img is None:
                log("WARN: snapshot None @%d, skip frame" % t_frame)
                time.sleep_ms(10)
                continue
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
        if not trace_done and state == 0:
            log("TRACE: detected, before send")
        if time.ticks_diff(now, last_send) >= SEND_MS:
            send(order, dx, dy, deg, aligned, state)
            last_send = now
        if not trace_done and state == 0:
            log("TRACE: send done, before draw")

        if DEBUG_MODE:
            # ★320x240 原图直接显示（占屏幕左上角 1/4）
            draw_debug(img, slots, order, dx, dy, deg, aligned,
                       target_blob, clock.fps())
            if not trace_done and state == 0:
                log("TRACE: draw done, before show_image")
            Display.show_image(img)
            if not trace_done and state == 0:
                log("TRACE: show_image done")
                trace_done = True
        if time.ticks_diff(now, last_print) >= PRINT_MS:
            print("fps:%.1f order:%s dx:%d dy:%d deg:%.1f aligned:%d"
                  % (clock.fps(), order, dx, dy, deg, 1 if aligned else 0))
            last_print = now

        # ---- 诊断日志：每 LOG_MS 记一行状态；单帧超时单独告警 ----
        cost = time.ticks_diff(now, t_frame)
        if cost > FRAME_WARN_MS:
            log("SLOW frame %dms fps=%.1f" % (cost, clock.fps()))
        if time.ticks_diff(now, last_log) >= LOG_MS:
            log("fps=%.1f state=%d order=%s dx=%d dy=%d aligned=%d "
                "blobs=%d slots=%s raw=R%d/G%d/B%d cost=%dms"
                % (clock.fps(), state, order, dx, dy, 1 if aligned else 0,
                   len(slots), ",".join(sorted(slots.keys())),
                   raw_blobs["R"], raw_blobs["G"], raw_blobs["B"], cost))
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
