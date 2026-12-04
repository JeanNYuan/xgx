"""Host-side tests execute production perception logic without CanMV SDK."""
import ast
import importlib.util
from pathlib import Path
import struct
import sys
import types
import unittest

ROOT=Path(__file__).resolve().parents[3]
BLOCK=ROOT/'K230/block_detect'
sys.path.insert(0,str(BLOCK))
import vision_logic as V
import vision_config as C

def detection(color,x,y=C.CENTER_Y):return (color,x,y,(x-20,y-20,40,40))
def lock_second():
    tracker=V.MiddleTracker()
    for i in range(5):tracker.update([detection('G',200+i*5)],i*20)
    sample=tracker.update([detection('B',120)],100)
    assert tracker.count==2 and tracker.color=='B'
    return tracker,sample

class VisionTests(unittest.TestCase):
    def test_second_object_order_not_fixed_color(self):
        t,_=lock_second();self.assertEqual(t.count,2)
        s=t.update([detection('B',160),detection('R',280)],120)
        self.assertEqual(s.color,'B');self.assertEqual(s.dx,0)
    def test_first_object_needs_five_frames(self):
        t=V.MiddleTracker()
        for i in range(4):self.assertEqual(t.update([detection('G',100+i*20)],i*20).state,V.LOST)
        self.assertEqual(t.count,0)
        t.update([detection('G',180)],80);self.assertEqual(t.count,1)
    def test_no_cached_target_on_lost_frame(self):
        t,_=lock_second();t.update([detection('B',160)],120)
        s=t.update([],140)
        self.assertEqual((s.color,s.aligned,s.state,s.rect),('?',False,V.LOST,None))
    def test_identity_survives_loss_without_stealing_next_block(self):
        t,_=lock_second()
        self.assertEqual(t.update([],800).state,V.LOST)
        self.assertEqual(t.update([detection('R',160)],820).state,V.LOST)
        self.assertEqual(t.update([detection('B',170)],840).color,'B')
        self.assertEqual(t.count,2)
    def test_rect_and_wire_use_same_current_geometry(self):
        t,_=lock_second();d=detection('B',180,130);s=t.update([d],120)
        self.assertEqual((s.dx,s.dy,s.rect),(20,C.Y_SIGN*(130-C.CENTER_Y),d[3]))
        self.assertEqual(s.state,V.TARGET_READY);self.assertFalse(s.aligned)
    def test_pickup_visible_offcenter_is_tracking(self):
        t=V.PickupTracker();s=t.update([detection('B',220)],set())
        self.assertEqual(s.state,V.TRACKING);self.assertFalse(s.aligned)
    def test_pickup_excludes_taken_and_keeps_identity(self):
        t=V.PickupTracker();s=t.update([detection('R',280),detection('B',160)],{'R'})
        self.assertEqual(s.color,'B')
        self.assertEqual(t.update([detection('G',280)],set()).state,V.LOST)
    def test_ring_first_visible_requests_stop_but_not_aligned(self):
        t=V.RingTracker('R',0)
        self.assertEqual(t.update([detection('R',220)],999).state,V.LOST)
        s=t.update([detection('R',220)],1000)
        self.assertEqual(s.state,V.TARGET_READY);self.assertFalse(s.aligned)
        self.assertTrue(t.update([detection('R',160)],1020).aligned)
    def test_ring_phase_does_not_accept_other_color(self):
        self.assertEqual(V.RingTracker('R',0).update([detection('B',160)],2000).state,V.LOST)
    def test_phase_retry_is_idempotent(self):
        s=V.VisionSession();self.assertTrue(s.command('$PHASE,1,4,R',0));tracker=s.ring
        self.assertTrue(s.command('$PHASE,1,4,R',900));self.assertIs(s.ring,tracker)
        self.assertEqual(s.update([detection('R',220)],1000).state,V.TARGET_READY)
    def test_middle_restart_new_session_only(self):
        s=V.VisionSession();s.middle,_=lock_second();t=s.middle
        self.assertTrue(s.command('$MIDDLE,1',200));self.assertIs(s.middle,t)
        self.assertTrue(s.command('$MIDDLE,2',220));self.assertEqual(s.middle.count,0)
    def test_stop_never_freezes_or_resets_sensor(self):
        s=V.VisionSession();s.middle,_=lock_second();t=s.middle
        self.assertTrue(s.command('$STOP',200));self.assertIs(s.middle,t)
        self.assertEqual(s.update([detection('B',160)],220).color,'B')
    def test_malformed_commands_leave_state_unchanged(self):
        s=V.VisionSession()
        for text in ('$PHASE,0,4,R','$PHASE,1,7,R','$PHASE,1,4,Y','$PHASE,x,4,R','$MIDDLE,2,extra','$PHASE,1,4,RGB'):
            self.assertFalse(s.command(text,0),text)
        self.assertEqual((s.mode,s.session),('middle',1))
    def test_wire_exact_fields(self):
        s=V.VisionSession();s.command('$PHASE,9,4,R',0)
        p=s.encode(s.update([detection('R',160,C.CENTER_Y+8)],1000))
        self.assertEqual(p,b'$P,9,4,R,0,-8,0,1,2\n')

def load_functions(path,names,globals):
    tree=ast.parse(path.read_text(encoding='utf-8-sig'))
    nodes=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in names]
    exec(compile(ast.Module(body=nodes,type_ignores=[]),str(path),'exec'),globals)
    return globals

class DetectorTests(unittest.TestCase):
    def test_ring_and_color_fallback_both_detect_target(self):
        class Blob:
            def pixels(self):return 1000
            def cx(self):return 160
            def cy(self):return 120
            def w(self):return 40
            def h(self):return 40
            def x(self):return 140
            def y(self):return 100
            def rect(self):return (140,100,40,40)
        class Image:
            def __init__(self,solid):self.solid=solid
            def find_blobs(self,*args,**kwargs):return ([Blob()] if self.solid else []) if 'roi' in kwargs else [Blob()]
        g=load_functions(BLOCK/'vision_detection.py',{'detect_rings'},{'C':C})
        self.assertEqual(g['detect_rings'](Image(True),'R'),[('R',160,120,(140,100,40,40))])
        self.assertEqual(g['detect_rings'](Image(False),'R'),[('R',160,120,(140,100,40,40))])

class LineTests(unittest.TestCase):
    def test_crc_pixel_frame_and_stop_keeps_streaming(self):
        class Clock:
            def tick(self):pass
            def fps(self):return 50
        class Time:
            now=0
            def clock(self):return Clock()
            def ticks_ms(self):return self.now
            def ticks_diff(self,a,b):return a-b
            def sleep_ms(self,ms):self.now+=ms
        time=Time()
        class OS:
            def exitpoint(self):time.now+=20
        class UART:
            def __init__(self):self.count=0;self.output=[]
            def read(self):
                self.count+=1
                return b'$RUN\n' if self.count==1 else b'$STOP\n' if self.count==2 else None
            def write(self,data):self.output.append(data)
        class Pipeline:
            count=0
            def get_frame(self):
                self.count+=1
                if self.count>3:raise StopIteration
                return object()
            def show_image(self):pass
        g={'struct':struct,'ERROR_PX_MAX':320,'time':time,'os':OS(),'rgb888p_size':[640,480],
           'HEADLESS':True,'SESSION':0,'UART_SEND_INTERVAL_MS':20,'DEBUG_LOG_ENABLE':False,
           'get_img_info':lambda img:(640,480,0),'update_threshold':lambda *args:None,
           'get_line_state':lambda *args:{'error':100,'place':0,'line_x':420}}
        sys.path.insert(0,str(ROOT/'K230/line_follow'))
        import line_runtime as runtime
        import line_protocol as protocol
        import ring_telemetry
        class Tracker:
            threshold=50
            def update(self,*args):return {'error':100,'place':0,'line_x':420}
        runtime.time=time;runtime.os=g['os']
        runtime.LineTracker=Tracker
        runtime.get_img_info=g['get_img_info']
        g.update({'run_refcar':runtime.run_refcar,'Proto':protocol.Proto,'crc8':protocol.crc8})
        uart=UART()
        with self.assertRaises(StopIteration):g['run_refcar'](Pipeline(),uart,g['Proto']())
        self.assertEqual(len(uart.output),3)
        for frame in uart.output:
            self.assertEqual(frame[:4],b'\xaa\x55\x03\x22');self.assertEqual(frame[5:8],b'\x64\x00\x00')
            self.assertEqual(frame[-1],g['crc8'](frame[2:-1]))
    def test_every_runtime_python_file_parses(self):
        for relative in ('block_detect/main.py','block_detect/vision_logic.py','block_detect/vision_config.py',
                         'block_detect/vision_detection.py','block_detect/vision_transport.py',
                         'line_follow/app.py','line_follow/line_logic.py','line_follow/line_runtime.py',
                         'line_follow/line_protocol.py','line_follow/ring_telemetry.py'):
            ast.parse((ROOT/'K230'/relative).read_text(encoding='utf-8-sig'))

if __name__=='__main__':unittest.main(verbosity=2)
