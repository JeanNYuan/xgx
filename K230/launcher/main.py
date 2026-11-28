# ================= 用户可调参数（所有校准项集中在这里） =================
DEBUG_MODE   = True          # True=开启屏幕可视化；比赛改 False
GRAY_THRESH  = 60            # 灰度二值化阈值（黑线低于此值），PC离线脚本标定后填入

# ---- 画面与 ROI ----
W, H         = 320, 240
ROI_NEAR     = (90, 170, 140, 60)    # 近区 ROI: (x,y,w,h)，即时纠偏，权重高
ROI_FAR      = (100, 60,  120, 60)   # 远区 ROI：弯道预判，权重低
W_NEAR       = 0.7           # 近区误差权重
W_FAR        = 0.3           # 远区误差权重

# ---- ★ 居中判定参数（重点可调区）----
CENTER_X             = 160.0 # 画面基准中心 x（镜头安装若有横向偏差，改这里校准）
CENTER_TOL_PX        = 6.0   # 线中心距 CENTER_X 小于该像素数 → 判定"居中"
VERTICAL_ANGLE_TOL   = 8.0   # 拟合线与竖直方向夹角容差（度），线要"往前面竖直"
ANGLE_REF            = 90.0  # 竖直参考角（get_regression 返回 0~180，竖直=90）
LOST_MAX_FRAMES      = 10    # 连续丢线帧数上限，超过上报 99
CURVE_DTH_THRESHOLD  = 15.0  # 远区角度单向变化率阈值(度/帧区间)，判入弯

# ---- ★ 十字检测参数（停车触发，state=3）----
CROSS_ROI     = (40, 60, 240, 130)  # 十字检测带 (x,y,w,h)
CROSS_MIN_W   = 130     # 色块宽度超过此值 = 横线（竖线宽只有~30px）
CROSS_MIN_H   = 10      # 色块最小高度（三条横线合并后 ~20px+）
CROSS_STABLE  = 2       # 连续 N 帧检测到才触发，防单帧噪声

# ---- 串口 ----
UART_ID, UART_BAUD = 2, 115200
# =========================================================================

import time, math, struct
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *
import image, os, sys

sensor = None
uart = None
has_display = False
os.exitpoint(os.EXITPOINT_ENABLE)

# ---------------- 初始化 ----------------
def init():
    global sensor, uart, has_display
    fpioa = FPIOA()
    fpioa.set_function(11, FPIOA.UART2_TXD)
    fpioa.set_function(12, FPIOA.UART2_RXD)
    uart = UART(UART_ID, UART_BAUD)

    sensor = Sensor(width=W, height=H)
    sensor.reset()
    sensor.set_framesize(width=W, height=H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    # ★ 固定曝光：关自动曝光/增益，参数与录素材时保持一致
    sensor.set_auto_exposure(False, exposure_us=20000)
    sensor.set_auto_gain(False, gain_db=10)

    # ★ 屏幕降级：ST7701 失败→虚拟输出→无显示（程序照跑，走 IDE/串口调试）
    if DEBUG_MODE:
        for drv, wh in ((Display.ST7701, (640, 480)), (Display.VIRT, (W, H))):
            try:
                Display.init(drv, width=wh[0], height=wh[1], to_ide=True)
                has_display = True
                print("display init ok:", drv)
                break
            except Exception as e:
                print("display init failed:", drv, e)
    else:
        Display.init(Display.VIRT, width=W, height=H, fps=60)
        has_display = True
    MediaManager.init()
    sensor.run()
    print("init ok, center_x =", CENTER_X, "display:", has_display)

# ---------------- 核心处理 ----------------
def process_line(gray):
    """返回 (err_pixel, angle, center_x_px, found)。angle 为拟合线角度(0~180)。"""
    points = []
    err_sum, w_sum = 0.0, 0.0
    angle_main, cx_main = 0.0, CENTER_X
    ok_cnt = 0

    for (rx, ry, rw, rh), wgt in ((ROI_NEAR, W_NEAR), (ROI_FAR, W_FAR)):
        blob = gray.get_regression([(rx, ry, rw, rh)], threshold=GRAY_THRESH,
                                   area_threshold=80, pixels_threshold=80)
        if blob is None:
            continue
        ok_cnt += 1
        cx = blob.cx() + rx  # get_regression 返回 ROI 内坐标，还原到全图
        cy = blob.cy() + ry
        ang = blob.theta()  # 线角度
        points.append((cx, cy, ang))
        err_sum += (cx - CENTER_X) * wgt
        w_sum += wgt
        if wgt == W_NEAR:  # 近区线作为主参考
            angle_main, cx_main = ang, cx

    if ok_cnt == 0:
        return None
    err_pixel = err_sum / w_sum if w_sum else 0.0
    return err_pixel, angle_main, cx_main, points

LOOKAHEAD_Y = ROI_NEAR[1]   # ★ 前视点行 = 近区ROI顶端；调小=看得更远、转向更预判

# ---------------- ★ 方向矢量（矢量转向输出） ----------------
def steering_vector(points):
    """
    车身位置近似 = 画面底边中心 (CENTER_X, H)。
    前视点 = 近区拟合线与 LOOKAHEAD_Y 的交点。
    返回归一化方向矢量 (vx, vy) 和航向角 heading（0=正前，正=右偏，单位°）。
    底盘直接用 heading 做航向环，或用 vx 做差速转向即可。
    """
    if not points:
        return 0.0, -1.0, 0.0
    cx, cy, ang = points[0]  # 近区线
    a = math.radians(ang)
    if abs(math.sin(a)) < 1e-6:
        return 0.0, -1.0, 0.0
    t = (LOOKAHEAD_Y - cy) / math.sin(a)
    lx = cx + t * math.cos(a)
    lx = min(max(lx, 0), W - 1)
    vx = lx - CENTER_X
    vy = LOOKAHEAD_Y - H  # 负值（向上）
    n = math.hypot(vx, vy)
    vx, vy = vx / n, vy / n
    return vx, vy, math.degrees(math.atan2(vx, -vy))

# ---------------- ★ 十字检测 ----------------
def detect_cross(gray):
    """在检测带内找横向宽色块：三条横线 merge 后宽度远超竖线。
    返回 (is_cross, blob或None)。"""
    blobs = gray.find_blobs([GRAY_THRESH], roi=CROSS_ROI, merge=True,
                            margin=15, area_threshold=400)
    for b in blobs:
        if b.w() >= CROSS_MIN_W and b.h() >= CROSS_MIN_H:
            return True, b
    return False, None

# ---------------- 状态机 ----------------
def judge_state(points, prev_angle, lost_cnt):
    """返回 (state, err_cm, center_ok)"""
    if points is None:
        lost_cnt += 1
        if lost_cnt >= LOST_MAX_FRAMES:
            return 99, 0.0, False   # 丢线
        return 98, 0.0, False       # 短暂丢失（98=保持上一状态）

    near_ang = points[0][2]
    # 弯道：拟合角度明显偏离竖直
    if abs(angle_diff(near_ang, ANGLE_REF)) > 25.0:
        state = 1 if near_ang > ANGLE_REF else 2   # 左弯/右弯
    else:
        state = 0
    return state

def angle_diff(a, b):
    """0~180 环形角度差"""
    d = abs(a - b) % 180.0
    return d if d <= 90.0 else 180.0 - d

# ---------------- ★ 居中判定 ----------------
def check_centered(err_pixel, angle, state):
    """
    车在正中央 = 线在前方基本竖直 + 线中心在画面基准中心附近。
    两个条件都满足返回 True。
    """
    if state not in (0, 98):
        return False
    vertical_ok = angle_diff(angle, ANGLE_REF) <= VERTICAL_ANGLE_TOL
    center_ok   = abs(err_pixel) <= CENTER_TOL_PX
    return vertical_ok and center_ok

# ---------------- 可视化（仅调试） ----------------
def draw_debug(img, points, err_pixel, state, centered, vx, vy, cross_blob=None):
    img.draw_rectangle(ROI_NEAR, color=(0, 255, 0), thickness=2)   # 近区-绿
    img.draw_rectangle(ROI_FAR,  color=(0, 128, 255), thickness=2) # 远区-橙
    if cross_blob is not None:
        img.draw_rectangle(cross_blob.rect(), color=(255, 0, 255), thickness=3)  # 十字-紫
    if points:
        for cx, cy, ang in points:
            L = 60
            a = math.radians(ang)
            dx, dy = L * math.cos(a), L * math.sin(a)  # 角度自水平起算，竖直=90
            img.draw_line(int(cx-dx), int(cy-dy), int(cx+dx), int(cy+dy),
                          color=(255, 0, 0), thickness=2)          # 拟合线-红
        img.draw_cross(points[0][0], points[0][1], color=(255, 255, 0), size=6)
    # 方向矢量箭头-红（车底中心指向前视点）
    img.draw_arrow(int(CENTER_X), H - 1,
                   int(CENTER_X + vx * 90), int(H - 1 + vy * 90),
                   color=(255, 0, 0), thickness=3)
    img.draw_line(int(CENTER_X), 0, int(CENTER_X), H, color=(0, 255, 255), thickness=1)
    img.draw_string(4, 4, "err:%.1f st:%d" % (err_pixel, state), color=(255,255,255), scale=1.5)
    img.draw_string(4, 24, "vec:%.2f,%.2f" % (vx, vy), color=(255,0,0), scale=1.5)
    tag = "CENTERED" if centered else ""
    img.draw_string(4, 44, tag, color=(0,255,0), scale=1.5)

# ---------------- 串口 ----------------
def send(err_pixel, angle, err_cm, state, vx, vy, heading):
    # 协议 v2：末尾追加方向矢量 vx,vy（归一化）与航向角 heading(°)
    uart.write(("$%.2f,%.1f,%.2f,%d,%.3f,%.3f,%.1f\n"
                % (err_pixel, angle, err_cm, state, vx, vy, heading)).encode())

# ---------------- 主循环 ----------------
def main():
    init()
    prev_angle, lost_cnt, prev_state = ANGLE_REF, 0, 0
    cross_cnt = 0            # 十字稳定计数
    cross_blob = None
    clock = time.clock()
    while True:
        os.exitpoint()
        clock.tick()
        img = sensor.snapshot(chn=CAM_CHN_ID_0).copy()
        gray = img.to_grayscale(copy=True)
        gray.gaussian(1)

        res = process_line(gray)
        if res is None:
            lost_cnt += 1
            if lost_cnt >= LOST_MAX_FRAMES:
                state = 99
            else:
                state = 98  # 保持
            err_pixel, angle, err_cm = prev_state * 0.0, prev_angle, 0.0
            centered = False
            vx, vy, heading = 0.0, -1.0, 0.0  # 丢线：矢量保持直行，state 告诉底盘处理
            points = None
        else:
            lost_cnt = 0
            err_pixel, angle, cx_main, points = res
            state = judge_state(points, prev_angle, 0)
            # 弯道时放宽居中容差，直道严格
            tol = CENTER_TOL_PX * (2.5 if state in (1, 2) else 1.0)
            vertical_ok = angle_diff(angle, ANGLE_REF) <= (VERTICAL_ANGLE_TOL * (2.0 if state in (1,2) else 1.0))
            centered = vertical_ok and abs(err_pixel) <= tol
            prev_angle, prev_state = angle, state
            vx, vy, heading = steering_vector(points)

        # ★ 十字检测（优先级最高，触发后 state=3 让底盘停车）
        hit, blob = detect_cross(gray)
        cross_cnt = cross_cnt + 1 if hit else 0
        if cross_cnt >= CROSS_STABLE:
            state = 3   # CROSS：覆盖寻线状态，通知底盘停车
            cross_blob = blob

        if DEBUG_MODE:
            draw_debug(img, points, err_pixel, state, centered, vx, vy, cross_blob)
            if has_display:
                Display.show_image(img)

        send(err_pixel, angle, err_pixel * 0.05, state, vx, vy, heading)  # err_cm 系数待透视标定后替换
        print("fps:%.1f err:%.1f ang:%.1f st:%d hdg:%.1f" % (clock.fps(), err_pixel, angle, state, heading))

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    finally:
        if sensor: sensor.stop()
        MediaManager.deinit()
