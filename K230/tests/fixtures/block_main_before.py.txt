"""K230 block/ring camera hardware adapter.

Deploy this entire directory as /sdcard/apps/block_detect/. The root boot file
continues to call apps.block_detect.main.main(). No motors are controlled here.
"""
import math
import os
import time
from machine import UART, FPIOA
from media.sensor import Sensor, CAM_CHN_ID_0
from media.display import Display
from media.media import MediaManager
try:
    from . import vision_config as C
    from .vision_logic import VisionSession
    from .vision_log import VisionLog
except ImportError:
    import vision_config as C
    from vision_logic import VisionSession
    from vision_log import VisionLog

def create_hardware():
    pins=FPIOA()
    pins.set_function(C.UART_TX_PIN,FPIOA.UART1_TXD)
    pins.set_function(C.UART_RX_PIN,FPIOA.UART1_RXD)
    uart=UART(C.UART_ID,C.UART_BAUD)
    sensor=Sensor(width=C.WIDTH,height=C.HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=C.WIDTH,height=C.HEIGHT,chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565,chn=CAM_CHN_ID_0)
    # These SDK methods are absent in some CanMV firmware versions.
    for name,args in (
        ("set_auto_exposure",{"exposure_us":20000}),
        ("set_auto_gain",{"gain_db":8}),
        ("set_auto_wb",{"rgb_gain_db":(60,60,60)}),
    ):
        method=getattr(sensor,name,None)
        if method is not None:
            try:method(False,**args)
            except Exception:pass  # optional SDK calibration API
    if C.DISPLAY_ENABLED:
        Display.init(Display.ST7701,width=640,height=480,to_ide=True)
    MediaManager.init()
    sensor.run()
    return sensor,uart

def detect_blocks(img):
    """One scan per color. Preserve the calibrated area/aspect thresholds."""
    detections=[]
    for color in "RGB":
        best=None
        for blob in img.find_blobs(C.LAB_TH[color],area_threshold=C.BLOCK_AREA_MIN,merge=True,margin=20):
            aspect=blob.w()/max(blob.h(),1)
            if C.BLOCK_ASPECT_MIN<=aspect<=C.BLOCK_ASPECT_MAX:
                if best is None or blob.pixels()>best.pixels():best=blob
        if best is not None:
            detections.append((color,best.cx(),best.cy(),best.rect()))
    return detections

def detect_rings(img,color):
    """Prefer hollow rings; preserve the proven moving-ring color fallback.

    Dashed rings seen while driving may be cropped or blurred into arcs and
    fail the radius/aspect/core gates. The ring phase already selects the
    target color; its tracker owns the pickup-departure grace period.
    """
    detections=[]
    if color not in ("R","G","B"):return detections
    blobs=img.find_blobs(C.LAB_TH[color],area_threshold=C.RING_AREA_MIN,
                         merge=True,margin=C.RING_MERGE_MARGIN)
    for blob in blobs:
        radius=max(blob.w(),blob.h())/2
        aspect=blob.w()/max(blob.h(),1)
        if not C.RING_RADIUS_MIN<=radius<=C.RING_RADIUS_MAX or not 0.72<=aspect<=1.38:
            continue
        cx,cy=blob.x()+blob.w()//2,blob.y()+blob.h()//2
        core=img.find_blobs(C.LAB_TH[color],area_threshold=C.RING_CORE_AREA,
                            roi=(max(cx-8,0),max(cy-8,0),16,16),merge=True)
        if not core:
            detections.append((color,cx,cy,blob.rect()))
    if not detections and blobs:
        # Same fallback as the original stage_ring/find_color_loose path.
        best=max(blobs,key=lambda blob:blob.pixels())
        detections.append((color,best.cx(),best.cy(),best.rect()))
    return detections

def draw_sample(img,detections,sample,session):
    for color,cx,cy,rect in detections:
        img.draw_rectangle(rect,color=(0,255,0),thickness=1)
    if sample.rect is not None:
        img.draw_rectangle(sample.rect,color=(255,255,0),thickness=3)
        img.draw_string(sample.rect[0],max(sample.rect[1]-14,0),"TX "+sample.color,
                        color=(255,255,0),scale=1.5)
    img.draw_cross(C.CENTER_X,C.CENTER_Y,color=(255,0,0),size=12,thickness=2)
    img.draw_string(4,4,"%s phase:%d TX:%s st:%d" %
                    (session.mode,session.phase,sample.color,sample.state),color=(255,255,255),scale=1.5)
    img.draw_string(4,24,"dx:%d dy:%d aligned:%d" %
                    (sample.dx,sample.dy,int(sample.aligned)),color=(255,255,0),scale=1.5)
    Display.show_image(img)

def main():
    sensor=None
    log=VisionLog(C.LOG_PATH)
    session=VisionSession()
    rx_text=""
    last_send=last_print=0
    os.exitpoint(os.EXITPOINT_ENABLE)
    try:
        sensor,uart=create_hardware()
        log.event("READY", "sensor running; UART1 115200; sample interval 250ms")
        log.flush(force=True)
        while True:
            os.exitpoint()
            now=time.ticks_ms()
            try:data=uart.read()
            except Exception as error:
                log.event("RX_ERROR", repr(error))
                data=None
            if data:
                rx_text+=data.decode("utf-8","ignore")
                while "\n" in rx_text:
                    line,rx_text=rx_text.split("\n",1)
                    accepted=session.command(line,now)
                    log.event("RX", "command=%r accepted=%r sid=%d phase=%d mode=%s" %
                              (line,accepted,session.session,session.phase,session.mode))
                if len(rx_text)>96:
                    log.event("RX_OVERFLOW", repr(rx_text))
                    rx_text=""
            try:
                frame=sensor.snapshot(chn=CAM_CHN_ID_0)
                if frame is None:
                    log.event("CAMERA_EMPTY", "snapshot returned None")
                    log.flush()
                    time.sleep_ms(5)
                    continue
                img=frame.copy()
            except Exception as error:
                log.event("CAMERA_ERROR", repr(error))
                log.flush()
                time.sleep_ms(5)
                continue  # no synthetic sample: F407 detects a real stream timeout
            detections=detect_rings(img,session.target) if session.mode=="ring" else detect_blocks(img)
            sample=session.update(detections,now)
            sent=None
            if time.ticks_diff(now,last_send)>=C.SEND_INTERVAL_MS:
                packet=session.encode(sample)
                try:
                    written=uart.write(packet)
                    sent=packet
                    if written != len(packet):
                        log.event("TX_SHORT", "written=%r packet=%r" % (written,packet))
                except Exception as error:
                    log.event("TX_ERROR", repr(error))
                last_send=now
            log.sample(session,detections,sample,sent)
            if C.DISPLAY_ENABLED:draw_sample(img,detections,sample,session)
            if C.PRINT_INTERVAL_MS and time.ticks_diff(now,last_print)>=C.PRINT_INTERVAL_MS:
                print(session.encode(sample).decode().strip())
                last_print=now
    except Exception as error:
        log.event("CRASH", repr(error))
        raise
    finally:
        log.event("EXIT", "perception stopped")
        log.flush(force=True)
        if sensor is not None:sensor.stop()
        MediaManager.deinit()

if __name__=="__main__":
    try:main()
    except KeyboardInterrupt:pass
