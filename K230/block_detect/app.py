# -*- coding: utf-8 -*-
# ============================================================
# 物块识别+抓取对位 App（GUI 版，工创赛）
# 功能：爪夹正上方俯视摄像头。三色物块识别（红/绿/蓝）+ 抓取
#       对位 + 彩环放料。串口流式输出偏差/偏角/对准状态给电控。
# 检测逻辑 = k230_block/main.py 独立版原样移植（LAB find_blobs
#       + 圆形度过滤 + 工位归属 + 偏角 atan + 对位判定状态机），
#       图像源改为 launcher PipeLine 的 chn1（RGB565 640x480）。
#       ★ 独立版参数按 320x240 标定，GUI 帧 640x480 全部 ×2。
# 串口：UART1（FPIOA 9/10, 115200）——与循线板同款第一组串口接线。
#       物块板与循线板是两台独立设备，各自接各自的 UART1，互不冲突。
# ★★ 六阶段协议（2026-11-26）：主控串口主动触发，识别分两段各 3 阶段 ★★
#   主控→K230: $PHASE,1..6
#     阶段1~3=拿物块：★颜色不固定(三块顺序随机)，每次取画面里最靠右的彩色物块，
#                  已扫过的(x位置)排除；物块被拿走后只剩黑环(不识别)→下个自然是最右
#     阶段4~6=放料圆环：★图像倒着，从右往左=蓝/红/绿 → 4=蓝环 5=红环 6=绿环
#              $STOP         (待命, 停止识别上报)
#   K230→主控: $P,<phase>,<color>,<dx>,<dy>,<deg_x100>,<aligned>,<state>  每20ms
#              $OK,<phase>,<color>   对准完成瞬间发一次(边沿)
#   state: 0=待命 1=跟踪中 2=对准完成 8=目标不在画面
#   ★ 收到 $PHASE,n 才开始识别上报；颜色由 K230 识别后上报(不靠主控预设)
# GUI = v7.1 BaseApp 外壳：launcher 图标 + 触摸左上角返回 + 崩溃弹窗(error_log.txt)
# ============================================================
import lvgl as lv
import os, sys, gc, time, math, _thread
from ybMain.base_app import BaseApp
from machine import TOUCH, UART, FPIOA
import image
from media.sensor import *      # CAM_CHN_ID_1（RGB565 显示尺寸通道）
from media.display import *
from media.media import *

tp = TOUCH(0)   # 触摸（返回 launcher 用）

# ---- 用户可调参数（★ 640x480 帧，独立版 320x240 参数 ×2）----
DEBUG_MODE   = True
PHASE        = 0        # ★ 当前阶段 0=待命(未收到 $PHASE) 1~3=物块 4~6=圆环
# ★阶段1~3 颜色不固定(随机顺序)，取最右彩色物块；阶段4~6 图像倒置,从右往左=蓝红绿
PHASE_COLOR  = {4:"B", 5:"R", 6:"G"}   # 仅圆环阶段固定颜色；物块阶段按位置取
TAKEN_X      = []        # 已扫描/拿走的物块 x 位置（阶段1~3 排除用）
TAKEN_TOL_X  = 50        # 距已扫位置 <50px 视为同一块，跳过
# ★工位参数：从 main.py(320x240) 移植，GUI 帧 640x480 坐标 ×2
SLOT_X       = [170, 320, 470]  # 三个工位中心 x（main.py [85,160,235] ×2）
SLOT_TOL     = 80       # 色块质心距工位中心最大距离（main.py 40 ×2）
AREA_MIN     = 10000    # 最小色块面积(px^2)（320x240 版 2500 ×4）
STABLE_N     = 3        # 色序稳定 N 帧才上报（对位偏差不受此限制，连续发）

# ---- 对位参数（★上车标定；F_PX 独立版 260 ×2=520，同视场角像素坐标翻倍）----
F_PX          = 520.0
ALIGN_TOL_DEG = 3.0
DY_TOL_PX     = 15
ALIGN_HOLD_N  = 3
SEND_MS       = 20      # 流式上报节流(ms)

# ---- 实心块中心命中判据（find_color 用，640x480 帧）----
# 注释见 find_color：中心 32x32 窗内同色像素达阈值才算实心块（排除空心环带）
RING_CORE_ROI_HALF = 16          # 中心窗口半边长 → 32x32
RING_CORE_AREA     = 300         # 窗内同色像素阈值（实测实心块≈400，环带≈0）

# ---- 圆环检测参数（★2026-11-26 重写为同心多层检测，5张实拍全通过）----
# 原理：三层同心环 = 3 个同心连通域(半径比≈1:0.83:0.64)，实心物块只有 1 层。
#       不做 margin 焊接(会把三层焊成实心盘)、不靠固定半径范围(特写 r 达 130)。
RING_ALIGN_TOL_DEG = 2.0
RING_DY_TOL_PX     = 10
RING_HOLD_N        = 4
RING_COMP_AREA_MIN = 400     # 单层连通域最小面积（实测内层最小 1001）
RING_R_MIN, RING_R_MAX = 20, 200  # 外环半径范围(px)（全景 r=60, 特写 r=130）
RING_AR_RATIO      = 0.45   # 层/外环半径比下限（实测 0.62~0.65）
RING_CENTER_TOL_R  = 0.18   # 同心判定容差 = 外环半径×此值
RING_CORE_FILL_MAX = 0.35   # 环心同色填充率 > 此值 = 已放置实心块

# LAB 阈值 (l_lo,l_hi,a_lo,a_hi,b_lo,b_hi) —— CanMV K230 是 LAB 空间
# ★ 2026-11-25 按实拍图重标（手机白平衡，真机顶灯仍需现场复核）：
#   红 a 主判据(阴影红块 a=21)；绿 a 强负(亮绿块 L 高达 73,旧上限 70 卡死)；
#   蓝 b 主判据(实拍蓝环 a≈0,旧 a≥15 漏检)
LAB_TH = {
    "R": [(20, 95, 12, 70, -15, 55)],     # 红
    "G": [(20, 95, -70, -20, -10, 60)],   # 绿
    "B": [(20, 95, -20, 45, -70, -15)],   # 蓝
}
W, H = 640, 480
GRAB_X, GRAB_Y = 320, 240  # 机械爪基准点=画面正中（640x480；2026-11-26 用户要求从 y=400 上移）

# ---- 串口：UART1 FPIOA 9/10（第一组串口，与循线板同款接线）----
UART_BAUD = 115200
_block_uart = None
uart = None   # send()/handle_rx() 引用的全局句柄，run_block 启动时绑定


def get_uart():
    """UART1 单例（App 重复启动不重复 init）"""
    global _block_uart
    if _block_uart is None:
        fpioa = FPIOA()
        fpioa.set_function(9, FPIOA.UART1_TXD)
        fpioa.set_function(10, FPIOA.UART1_RXD)
        _block_uart = UART(UART.UART1, UART_BAUD)
    return _block_uart


def find_color(img, key):
    """按 LAB 阈值找最大色块（圆形物块），返回 (cx, cy, w, h, blob) 或 None
    ★ 实拍验证（2026-11-25）三处修正：
      1) margin 20→6：环带虚弧闭运算会焊成大 blob 误报块（实测 area 虚高 3.8 倍）；
         margin=6 只焊高光裂缝，不焊虚线缺口
      2) 中心命中判据：blob 中心 32x32 窗内同色像素 ≥ RING_CORE_AREA 才算实心块，
         空心环带中心命中≈0（实测实心块≈400，环带≈0）
      3) 圆形度放宽到 0.7~1.6（侧视圆柱扁宽；环带 ar≈1 不受影响）"""
    blobs = img.find_blobs(LAB_TH[key], area_threshold=AREA_MIN, merge=True, margin=6)
    best = None
    for b in blobs:
        ar = b.w() / max(b.h(), 1)
        if not (0.7 <= ar <= 1.6):
            continue
        # 中心命中：实心块必过，环带必不过
        x0 = max(b.cx() - RING_CORE_ROI_HALF, 0)
        y0 = max(b.cy() - RING_CORE_ROI_HALF, 0)
        core = img.find_blobs(LAB_TH[key], area_threshold=RING_CORE_AREA,
                              roi=(x0, y0,
                                   min(RING_CORE_ROI_HALF * 2, img.width() - x0),
                                   min(RING_CORE_ROI_HALF * 2, img.height() - y0)),
                              merge=True)
        if not core:
            continue
        if best is None or b.pixels() > best.pixels():
            best = b
    if best is None:
        return None
    return best.cx(), best.cy(), best.w(), best.h(), best


def find_rightmost_block(img, taken_x):
    """★阶段1~3 用：三色物块顺序随机，取画面里最靠右的彩色物块。
    - 颜色不固定：R/G/B 三色都找，谁的 cx 最大取谁
    - 已扫描过的物块按 x 位置排除（TAKEN_X）；物块被拿走后只剩黑环，
      黑色不在 LAB_TH 里天然不识别，所以剩下里最右的就是下一块
    - 每帧只可能看到 1~3 块，取最右即可，不要求拍全
    返回 (cx, cy, color, blob) 或 None"""
    best = None
    for key in "RGB":
        r = find_color(img, key)
        if r is None:
            continue
        cx, cy, w, h, blob = r
        # 排除已扫描/拿走的物块（按 x 位置）
        if any(abs(cx - tx) < TAKEN_TOL_X for tx in taken_x):
            continue
        if best is None or cx > best[0]:
            best = (cx, cy, key, blob)
    return best


def detect(img):
    """返回 (order, slots{idx:(color,cx,cy,blob)})"""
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
    """★同心多层环检测（2026-11-26 重写，5 张实拍全通过）
    原理：三层同心环 = 3 个同心连通域(半径比≈1:0.83:0.64)；实心物块只有 1 层。
    步骤：①找同色各层连通域 ②按中心聚类(容差=外环r×0.18) ③≥2层同心且层半径比
          在 0.45~0.95 = 环 ④环心填充率<0.35 = 未放置(空环)。
    返回按 x 排序的未放置环 [(cx, cy, r_outer, n_layers)]。
    ★ 不焊接(margin)! 特写外环 r 达 130，旧 RING_R_MAX=100 会砍掉；旧 margin=18
      把三层焊成实心盘(fill≈0.55)，环心判定也失效——这是"干净环识别不行"的根因。"""
    blobs = img.find_blobs(LAB_TH[key], area_threshold=RING_COMP_AREA_MIN,
                           merge=False)
    comps = []
    for b in blobs:
        r = max(b.w(), b.h()) / 2
        ar = b.w() / max(b.h(), 1)
        if not (RING_R_MIN <= r <= RING_R_MAX):
            continue
        if not (0.72 <= ar <= 1.4):
            continue
        comps.append((b.cx(), b.cy(), r, b))

    # 按中心聚类（外环优先，内层归到最近的外环组）
    comps.sort(key=lambda c: -c[2])
    groups = []
    for c in comps:
        placed = False
        for g in groups:
            ox, oy, orr = g[0][0], g[0][1], g[0][2]
            tol = max(15, orr * RING_CENTER_TOL_R)
            if abs(c[0] - ox) < tol and abs(c[1] - oy) < tol:
                g.append(c)
                placed = True
                break
        if not placed:
            groups.append([c])

    rings = []
    for g in groups:
        g.sort(key=lambda c: -c[2])
        outer = g[0]
        if len(g) < 2:               # 只有一层 = 实心块，不是环
            continue
        ratios = [c[2] / outer[2] for c in g[1:]]
        if not all(RING_AR_RATIO < rr < 0.95 for rr in ratios):
            continue
        cx, cy = int(outer[0]), int(outer[1])
        # 环心填充率判定（原始 mask，窗口半宽=内层半径×0.5）
        inner_r = g[-1][2]
        core_half = max(8, int(inner_r * 0.5))
        x0 = max(cx - core_half, 0)
        y0 = max(cy - core_half, 0)
        cw = min(core_half * 2, img.width() - x0)
        ch = min(core_half * 2, img.height() - y0)
        core = img.find_blobs(LAB_TH[key], area_threshold=1,
                              roi=(x0, y0, cw, ch), merge=True)
        fill = sum(cb.pixels() for cb in core) / max(cw * ch, 1) if core else 0
        if fill > RING_CORE_FILL_MAX:   # 环心被实心块占据 = 已放置
            continue
        rings.append((cx, cy, round(outer[2]), len(g)))
    rings.sort(key=lambda t: t[0])
    return rings


def send_state(phase, color, dx, dy, deg, aligned, state):
    """六阶段状态上报：$P,<phase>,<color>,<dx>,<dy>,<deg_x100>,<aligned>,<state>"""
    uart.write(("$P,%d,%s,%d,%d,%d,%d,%d\n"
                % (phase, color, dx, dy, int(deg * 100),
                   1 if aligned else 0, state)).encode())


def send_ok(phase, color):
    """对准完成瞬间的一次性确认帧"""
    uart.write(("$OK,%d,%s\n" % (phase, color)).encode())


rx_buf = ""

def handle_rx():
    """接收主控指令：$PHASE,1..6 切阶段并开跑 / $STOP 待命 / 兼容旧 $SLOT/$TARGET/$MODE"""
    global rx_buf, PHASE, TAKEN_X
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
            try:
                n = int(line[7:])
                if 1 <= n <= 6:
                    PHASE = n
                    if n == 1:
                        TAKEN_X[:] = []   # 新一轮拿物块：清空已扫列表
                    desc = ("拿最右彩色块" if n <= 3
                            else "找%s环" % PHASE_COLOR[n])
                    print(">>> PHASE ->", n, "(%s)" % desc)
                else:
                    PHASE = 0
            except ValueError:
                pass
        elif line == "$STOP":
            PHASE = 0
            print(">>> STOP (待命)")
        # ---- 兼容旧指令（不切阶段，只作调试保留）----
        elif line.startswith("$TARGET,"):
            c = line[8:9].upper()
            if c in "RGB":
                print("TARGET(legacy) ->", c)


def draw_osd(osd, slots, order, dx, dy, deg, aligned, mode_text, target_text, fps):
    """标注画到 launcher OSD 层（检测帧 640x480 = OSD 640x480，坐标 1:1）"""
    # 工位分隔线
    for sx in SLOT_X:
        osd.draw_line(sx, 80, sx, 400, color=(0, 255, 255), thickness=1)
    # 检出的色块框
    for i, (key, cx, cy, blob) in slots.items():
        osd.draw_rectangle(blob.x(), blob.y(), blob.w(), blob.h(), (0, 255, 0), 2)
        osd.draw_string_advanced(blob.x(), blob.y() - 22, 20, key, (255, 255, 255))
    # 爪基准点十字（红）
    osd.draw_line(GRAB_X - 14, GRAB_Y, GRAB_X + 14, GRAB_Y, (255, 0, 0), 2)
    osd.draw_line(GRAB_X, GRAB_Y - 14, GRAB_X, GRAB_Y + 14, (255, 0, 0), 2)
    # 文本区
    osd.draw_string_advanced(4, 4, 22, "MODE:%s TARGET:%s ORDER:%s"
                             % (mode_text, target_text, order), (0, 255, 0))
    osd.draw_string_advanced(4, 34, 22, "dx:%d dy:%d deg:%.1f" % (dx, dy, deg), (255, 80, 0))
    if aligned:
        osd.draw_string_advanced(4, 64, 26, "ALIGNED!", (0, 255, 0))
    osd.draw_string_advanced(4, H - 34, 20, "FPS:%.1f" % fps, (200, 200, 200))


def run_block(pl):
    """六阶段检测主循环（GUI 环境：pl 为 launcher 实例，禁止 create/deinit/destroy）
    ★ 待命(PHASE=0)时只显示画面+收指令，不识别不上报；收到 $PHASE,n 才开跑。
    """
    global uart
    try:
        uart = get_uart()
        clock = time.clock()

        cur_phase = 0          # 本轮实际执行的阶段（跟随全局 PHASE）
        cur_block_x = None     # 阶段1~3 当前锁定的最右物块 x（对准OK时记入 TAKEN_X）
        align_cnt = 0
        grab_ok_sent = False
        last_send = 0
        frame_count = 0
        color = "?"
        dx = dy = 0
        deg = 0.0
        aligned = False
        state = 0
        slots = {}
        order = "???"

        while True:
            os.exitpoint()
            clock.tick()
            frame_count += 1

            # ★ 触摸屏幕左上角返回 launcher
            point = tp.read(1)
            if len(point):
                tpt = point[0]
                if tpt.event == TOUCH.EVENT_DOWN and tpt.x < 100 and tpt.y < 100:
                    raise KeyboardInterrupt

            handle_rx()
            img = pl.sensor.snapshot(chn=CAM_CHN_ID_1)   # RGB565 640x480

            # ---- 阶段切换：复位对准状态机，从头开始 ----
            if PHASE != cur_phase:
                cur_phase = PHASE
                align_cnt = 0
                grab_ok_sent = False
                aligned = False
                dx = dy = 0
                deg = 0.0
                if cur_phase == 0:
                    state = 0
                    color = "?"
                else:
                    state = 8
                    color = "?" if cur_phase <= 3 else PHASE_COLOR[cur_phase]
                    cur_block_x = None
                    desc = ("拿最右彩色块(已扫%d)" % len(TAKEN_X) if cur_phase <= 3
                            else "找%s环" % PHASE_COLOR[cur_phase])
                    print(">>> 阶段 %d 开始: %s" % (cur_phase, desc))

            if cur_phase == 0:
                # 待命：只显示画面, 不上报
                order, slots = "???", {}
            else:
                is_ring = cur_phase >= 4
                want = PHASE_COLOR.get(cur_phase, None)
                dx = dy = 0
                deg = 0.0
                on_target = False
                found = False

                if is_ring:
                    # ---- 阶段4/5/6：找对应颜色的空圆环 ----
                    rings = find_rings(img, want)
                    if rings:
                        rx, ry, rr, nl = rings[-1]   # 取最右一个环
                        dx, dy = int(rx - GRAB_X), int(ry - GRAB_Y)
                        deg = math.degrees(math.atan(dx / F_PX))
                        on_target = (abs(deg) <= RING_ALIGN_TOL_DEG
                                     and abs(dy) <= RING_DY_TOL_PX)
                        found = True
                        color = want
                    else:
                        color = "?"      # 该色环不在画面/已放置
                else:
                    # ---- 阶段1/2/3：★颜色随机，取最右彩色物块，排除已扫过的 ----
                    r = find_rightmost_block(img, TAKEN_X)
                    if r is not None:
                        cx, cy, key, blob = r
                        cur_block_x = cx
                        dx, dy = int(cx - GRAB_X), int(cy - GRAB_Y)
                        deg = math.degrees(math.atan(dx / F_PX))
                        on_target = (abs(deg) <= ALIGN_TOL_DEG
                                     and abs(dy) <= DY_TOL_PX)
                        found = True
                        color = key           # 颜色由识别结果上报，不预设
                    else:
                        color = "?"
                        cur_block_x = None

                state = 1 if found else 8
                hold_n = RING_HOLD_N if is_ring else ALIGN_HOLD_N
                if found and on_target:
                    align_cnt += 1
                    if align_cnt >= hold_n:
                        if not aligned:
                            print(">>> GRAB_OK 阶段%d %s 对准 (dx=%d dy=%d deg=%.1f)"
                                  % (cur_phase, color, dx, dy, deg))
                            # ★物块阶段：把这块的位置记入已扫列表，后续阶段不再取它
                            if not is_ring and cur_block_x is not None:
                                if cur_block_x not in TAKEN_X:
                                    TAKEN_X.append(cur_block_x)
                                print("    已扫物块 x=%d (共%d块)" % (cur_block_x, len(TAKEN_X)))
                            try:
                                send_ok(cur_phase, color)   # 对准瞬间一次性确认
                            except Exception:
                                pass
                        aligned = True
                        grab_ok_sent = True
                        state = 2
                    else:
                        aligned = False
                else:
                    align_cnt = 0
                    aligned = False
                    grab_ok_sent = False

            # ---- 流式上报（20ms 节流）----
            current_time = time.ticks_ms()
            if cur_phase > 0 and current_time - last_send >= SEND_MS:
                last_send = current_time
                try:
                    send_state(cur_phase, color, dx, dy, deg, aligned, state)
                except Exception:
                    pass

            # ---- OSD 标注 ----
            try:
                pl.osd_img.clear()
            except Exception:
                pass
            phase_text = "PHASE:%d %s" % (cur_phase,
                           ("待命" if cur_phase == 0 else
                            "拿%s块" % color if cur_phase <= 3 else "找%s环" % color))
            draw_osd(pl.osd_img, slots, order, dx, dy, deg, aligned,
                     phase_text, color, clock.fps())
            pl.show_image()

            if frame_count % 20 == 0:
                gc.collect()

    except KeyboardInterrupt:
        print("\n物块 App 停止")

    except Exception as e:
        print("物块 App 报错：", e)
        raise

    finally:
        # ★ pl/显示栈是 launcher 的，退出 App 不能 deinit/destroy
        pass


# =====================================================
# GUI 外壳（v7.1 同款：launcher 注册 + 触摸返回 + 崩溃弹窗）
# =====================================================
class App(BaseApp):
    def __init__(self, app_manager):
        try:
            with open("/sdcard/apps/block_detect/icon.png", 'rb') as f:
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
        super().__init__(app_manager, name="物块识别", icon=img_bg)
        self.pl = app_manager.pl

    def initialize(self):
        # ★ 无描述页：点图标直接开跑（2026-11-25 用户要求去掉介绍/启动页；
        #   原 _init_ui 在子线程建 LVGL 对象非线程安全，正是"启动按钮点不动"的根源）
        self._on_start(None)

    def _on_start(self, evt):
        try:
            run_block(self.pl)
        except Exception as e:
            log = "block_detect CRASH: %r\n" % e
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
                    title="物块程序错误",
                    content=str(e),
                    icon_symbol=lv.SYMBOL.WARNING,
                    btn_texts=["确定"],
                    width=480, height=300)
            except Exception:
                pass
        finally:
            try:
                pl_osd = self.pl.osd_img
                pl_osd.clear()
                self.pl.show_image()
            except Exception:
                pass
            gc.collect()
            time.sleep(0.1)
