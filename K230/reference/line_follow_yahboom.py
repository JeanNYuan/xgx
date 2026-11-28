# -*- coding: utf-8 -*-
# ============================================================
# K230 寻线 Demo（工创赛 · 教室环形赛道）
# 按亚博 PipeLine 规范编写：chn0→LCD 显示，chn1(RGB565)→视觉算法
# 运行方式：CanMV IDE 打开本文件运行，或由启动器调用
# 串口输出：$err,angle,err_cm,state,vx,vy,heading\n (UART2, 115200)
# state: 0直道 1左弯 2右弯 3十字停车 98保持 99丢线
# ============================================================

# ================= 用户可调参数 =================
GRAY_THRESH = 60            # 灰度二值化阈值（黑线 < 此值）
DEBUG_MODE  = True          # True=屏幕画标注

# ---- ROI（320x240 坐标系）----
ROI_NEAR = (90, 170, 140, 60)   # 近区：即时纠偏
ROI_FAR  = (100, 60, 120, 60)   # 远区：弯道预判
W_NEAR, W_FAR = 0.7, 0.3

# ---- 居中判定 ----
CENTER_X = 160.0            # 基准中心（校准镜头横向偏差）
CENTER_TOL_PX = 6.0         # 居中容差 px
VERTICAL_ANGLE_TOL = 8.0    # 竖直容差 °
ANGLE_REF = 90.0            # 竖直参考角

# ---- 十字检测 ----
CROSS_MIN_W = 130           # 色块宽超此值=横线
CROSS_MIN_H = 10
CROSS_STABLE = 2            # 连续N帧触发

# ---- 其它 ----
LOOKAHEAD_Y = ROI_NEAR[1]   # 前视点行
LOST_MAX_FRAMES = 10
UART_BAUD = 115200
VIS_W, VIS_H = 320, 240     # 视觉通道分辨率
# ================================================

import time, math, sys, os
sys.path.insert(0, "/sdcard")
from libs.PipeLine import PipeLine
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA
import image

os.exitpoint(os.EXITPOINT_ENABLE)


# ---------------- 串口（可选，失败不影响运行） ----------------
uart = None
try:
    fpioa = FPIOA()
    fpioa.set_function(11, FPIOA.UART2_TXD)
    fpioa.set_function(12, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, UART_BAUD)
except Exception as e:
    print("UART init failed(不影响视觉调试):", e)


def send(err, angle, err_cm, state, vx, vy, hdg):
    if uart:
        uart.write(("$%.2f,%.1f,%.2f,%d,%.3f,%.3f,%.1f\n"
                    % (err, angle, err_cm, state, vx, vy, hdg)).encode())


# ---------------- 核心算法 ----------------
def angle_diff(a, b):
    d = abs(a - b) % 180.0
    return d if d <= 90.0 else 180.0 - d


def process_line(gray):
    """双ROI最小二乘拟合 → (加权err, 近区角度, points)"""
    points, err_sum, w_sum = [], 0.0, 0.0
    angle_main = ANGLE_REF
    for (rx, ry, rw, rh), wgt in ((ROI_NEAR, W_NEAR), (ROI_FAR, W_FAR)):
        blob = gray.get_regression([(rx, ry, rw, rh)], threshold=GRAY_THRESH,
                                   area_threshold=80, pixels_threshold=80)
        if blob is None:
            continue
        cx, cy, ang = blob.x() + rw // 2, blob.y() + rh // 2, blob.theta()
        points.append((cx, cy, ang))
        err_sum += (cx - CENTER_X) * wgt
        w_sum += wgt
        if wgt == W_NEAR:
            angle_main = ang
    if not points:
        return None
    return err_sum / w_sum, angle_main, points


def steering_vector(points):
    """车底中心→前视点 的归一化方向矢量 (vx,vy) + 航向角"""
    if not points:
        return 0.0, -1.0, 0.0
    cx, cy, ang = points[0]
    a = math.radians(ang)
    if abs(math.sin(a)) < 1e-6:
        return 0.0, -1.0, 0.0
    t = (LOOKAHEAD_Y - cy) / math.sin(a)
    lx = min(max(cx + t * math.cos(a), 0), VIS_W - 1)
    vx, vy = lx - CENTER_X, LOOKAHEAD_Y - VIS_H
    n = math.sqrt(vx * vx + vy * vy)  # MicroPython 无 math.hypot
    vx, vy = vx / n, vy / n
    return vx, vy, math.degrees(math.atan2(vx, -vy))


def detect_cross(gray):
    """检测带内找横向宽色块（三条横线 merge 后远宽于竖线）"""
    blobs = gray.find_blobs([GRAY_THRESH], roi=(40, 60, 240, 130),
                            merge=True, margin=15, area_threshold=400)
    for b in blobs:
        if b.w() >= CROSS_MIN_W and b.h() >= CROSS_MIN_H:
            return True, b
    return False, None


def draw_debug(img, points, err, state, centered, vx, vy, cross_blob):
    img.draw_rectangle(ROI_NEAR, color=(0, 255, 0), thickness=2)
    img.draw_rectangle(ROI_FAR, color=(0, 128, 255), thickness=2)
    if cross_blob is not None:
        img.draw_rectangle(cross_blob.rect(), color=(255, 0, 255), thickness=3)
    if points:
        for cx, cy, ang in points:
            a = math.radians(ang)
            dx, dy = 60 * math.cos(a), 60 * math.sin(a)
            img.draw_line(int(cx - dx), int(cy - dy), int(cx + dx), int(cy + dy),
                          color=(255, 0, 0), thickness=2)
            img.draw_cross(cx, cy, color=(255, 255, 0), size=5)
    img.draw_arrow(int(CENTER_X), VIS_H - 1,
                   int(CENTER_X + vx * 90), int(VIS_H - 1 + vy * 90),
                   color=(255, 0, 0), thickness=3)
    img.draw_line(int(CENTER_X), 0, int(CENTER_X), VIS_H, color=(0, 255, 255), thickness=1)
    img.draw_string_advanced(4, 4, 16, "err:%.1f st:%d" % (err, state), color=(255, 255, 255))
    img.draw_string_advanced(4, 24, 16, "vec:%.2f,%.2f" % (vx, vy), color=(255, 0, 0))
    if centered:
        img.draw_string_advanced(4, 44, 16, "CENTERED", color=(0, 255, 0))


# ---------------- 主程序 ----------------
def main():
    pl = PipeLine(rgb888p_size=[VIS_W, VIS_H], display_size=[640, 480],
                  display_mode="lcd", osd_layer_num=4)
    pl.create(ch1_frame_size=[VIS_W, VIS_H])
    sensor = pl.sensor

    # 固定曝光（失败不致命，继续跑）
    try:
        sensor.set_auto_exposure(False, exposure_us=20000)
        sensor.set_auto_gain(False, gain_db=10)
    except Exception as e:
        print("固定曝光设置失败(用自动曝光继续):", e)

    prev_angle, lost_cnt = ANGLE_REF, 0
    cross_cnt, cross_blob = 0, None
    clock = time.clock()
    print(">>> line_follow running")

    while True:
        os.exitpoint()
        clock.tick()
        img = sensor.snapshot(chn=CAM_CHN_ID_1)          # RGB565 320x240
        gray = img.to_grayscale(copy=True)
        gray.gaussian(1)

        # --- 寻线 ---
        res = process_line(gray)
        if res is None:
            lost_cnt += 1
            state = 99 if lost_cnt >= LOST_MAX_FRAMES else 98
            err, angle = 0.0, prev_angle
            centered, points = False, None
            vx, vy, hdg = 0.0, -1.0, 0.0
        else:
            lost_cnt = 0
            err, angle, points = res
            far = points[1][2] if len(points) > 1 else points[0][2]
            d = angle_diff(far, ANGLE_REF)
            state = 0 if d <= 25.0 else (2 if far > ANGLE_REF else 1)
            tol = CENTER_TOL_PX * (2.5 if state in (1, 2) else 1.0)
            vtol = VERTICAL_ANGLE_TOL * (2.0 if state in (1, 2) else 1.0)
            centered = angle_diff(angle, ANGLE_REF) <= vtol and abs(err) <= tol
            prev_angle = angle
            vx, vy, hdg = steering_vector(points)

        # --- 十字检测（最高优先级）---
        hit, blob = detect_cross(gray)
        cross_cnt = cross_cnt + 1 if hit else 0
        if cross_cnt >= CROSS_STABLE:
            state = 3
            cross_blob = blob
        else:
            cross_blob = None

        if DEBUG_MODE:
            draw_debug(img, points, err, state, centered, vx, vy, cross_blob)
            Display.show_image(img, 160, 120, Display.LAYER_OSD3)  # 居中显示在640x480

        send(err, angle, err * 0.05, state, vx, vy, hdg)
        print("fps:%.1f err:%.1f ang:%.1f st:%d hdg:%.1f"
              % (clock.fps(), err, angle, state, hdg))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        import io
        buf = io.StringIO()
        sys.print_exception(e, buf)
        log = buf.getvalue()
        print("!!! CRASH:")
        print(log)
        try:
            with open("/sdcard/error_log.txt", "w") as f:
                f.write(log)
        except Exception:
            pass
        raise
