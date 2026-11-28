# -*- coding: utf-8 -*-
# ============ K230 双程序启动器 v2（修复按键双重检测 bug） ============
# 原理：开机瞬间按住板载 KEY → 直接调 ybMain 进亚博原厂界面
#       正常上电 → 跑 line_follow.py（异常时串口报错 + RGB 红灯闪）
# 注意：不再执行 main_yahboom_backup.py（它自己会查按键，导致按住=跳过演示）
# =====================================================================
import time

try:
    from ybUtils.YbKey import YbKey
    key = YbKey()
    run_yahboom = 0
    if key.is_pressed():
        time.sleep_ms(10)
        if key.is_pressed():
            run_yahboom = 1
except Exception as e:
    print("YbKey init failed:", e)
    run_yahboom = 0

if run_yahboom:
    print(">>> 按键启动：亚博原厂演示")
    from ybMain.main import *
    start()
else:
    print(">>> 正常启动：寻线程序")
    try:
        from ybUtils.YbRGB import YbRGB
        YbRGB().show_rgb((0, 20, 0))   # 绿灯=寻线程序运行中
    except Exception:
        pass
    try:
        exec(open("/sdcard/line_follow.py").read())
    except Exception as e:
        import sys
        print("!!! line_follow.py CRASH:", repr(e))
        sys.print_exception(e)
        try:
            from ybUtils.YbRGB import YbRGB
            strip = YbRGB()
            while True:
                strip.show_rgb((30, 0, 0)); time.sleep_ms(300)
                strip.show_rgb((0, 0, 0));  time.sleep_ms(300)
        except Exception:
            while True:
                time.sleep_ms(1000)
