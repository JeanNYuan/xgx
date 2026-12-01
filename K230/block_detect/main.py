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
#     dx,dy   = 目标色块相对爪基准点的像素偏差
#     deg_x100 = 水平偏角×100（atan(dx/F_PX)，正=物块在画面右侧）
#     aligned = 1=已对准（可下放爪夹） 0=未对准
#     state   = 0 识别成功 / 9 未识别满 3 块
#   接收指令：$SLOT,<0/1/2>\n  切换抓取目标工位（左/中/右）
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
    order = "".join(slots.get(i, ("?", 0, 0))[0] for i in range(3))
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


def draw_debug(img, slots, order, dx, dy, deg, aligned):
    for i, sx in enumerate(SLOT_X):
        img.draw_line(sx, 40, sx, 200, color=(0, 255, 255), thickness=1)
    for i, (key, cx, cy, blob) in slots.items():
        img.draw_rectangle(blob.rect(), color=(0, 255, 0), thickness=2)
        img.draw_string(blob.x(), blob.y() - 14, key, color=(255, 255, 255), scale=1.5)
        if i == GRAB_SLOT:
            img.draw_rectangle(blob.rect(), color=(255, 0, 255), thickness=2)
    img.draw_cross(GRAB_X, GRAB_Y, color=(255, 0, 0), size=12, thickness=2)
    img.draw_string(4, 4, "ORDER:" + order, color=(0, 255, 0), scale=1.5)
    img.draw_string(4, 26, "dx:%d dy:%d deg:%.1f" % (dx, dy, deg),
                    color=(255, 0, 0), scale=1.5)
    if aligned:
        img.draw_string(4, 48, "ALIGNED - GRAB!", color=(0, 255, 0), scale=2)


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
    clock = time.clock()
    while True:
        os.exitpoint()
        clock.tick()
        handle_rx()
        img = sensor.snapshot(chn=CAM_CHN_ID_0).copy()
        order, slots = detect(img)
        dx = dy = 0
        deg = 0.0
        state = 0 if "?" not in order else 9
        on_target = False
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
        else:
            # ★抓取模式默认：单块直接对准，多块选最靠右的；不再按 GRAB_SLOT 中工位归属
            r = find_rightmost_block(img)
            if r is None:
                state = 8   # 8 = 画面没有可识别物块
            else:
                cx, cy, key, blob = r
                dx, dy = int(cx - GRAB_X), int(cy - GRAB_Y)
                deg = math.degrees(math.atan(dx / F_PX))
                on_target = abs(deg) <= ALIGN_TOL_DEG and abs(dy) <= DY_TOL_PX

        # ★ 6号电机（龙门架上下）实际转向与协议 dy 约定相反：K230 侧统一取反后再判定/上报
        dy = -dy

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
            draw_debug(img, slots, order, dx, dy, deg, aligned)
            Display.show_image(img)
        print("fps:%.1f order:%s dx:%d dy:%d deg:%.1f aligned:%d"
              % (clock.fps(), order, dx, dy, deg, 1 if aligned else 0))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    finally:
        if sensor:
            sensor.stop()
        MediaManager.deinit()
