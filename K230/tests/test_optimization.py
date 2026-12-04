"""Behavior replay against uploaded source, plus framing and lifecycle regressions.
Run: python3 -B -m unittest discover -s K230/tests -v
"""

import ast
import importlib.util
from pathlib import Path
import random
import struct
import sys
import types
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "line_follow"), str(ROOT / "block_detect")]
import line_config as LC
import line_logic as L
import line_protocol as LP
import line_runtime as LR
import ring_telemetry as RT
import vision_config as BC
import vision_logic as B
from vision_transport import CommandLines


def baseline(name, extra=None):
    path = Path(__file__).with_name("fixtures") / name
    tree = ast.parse(path.read_text())
    nodes = []
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and getattr(node, "name", "") != "App":
            nodes.append(node)
        elif isinstance(node, ast.Assign):
            try:
                ast.literal_eval(node.value)
                nodes.append(node)
            except (ValueError, TypeError):
                pass
    env = {
        "struct": struct,
        "math": __import__("math"),
        "C": BC,
        "elapsed": lambda a, b: a - b,
        "time": types.SimpleNamespace(ticks_diff=lambda a, b: a - b),
    }
    if extra:
        env.update(extra)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec"), env)
    return env


class Frame:
    def __init__(self, runs, layout=0):
        self.runs = runs
        self.layout = layout
        self.shape = (3, 480, 640) if layout == 0 else (480, 640, 3)
        self.dimension_calls = 0

    def width(self):
        self.dimension_calls += 1
        return 640

    def height(self):
        self.dimension_calls += 1
        return 480

    def __getitem__(self, index):
        _, y, x = index if self.layout == 0 else (index[2], index[0], index[1])
        return 20 if any(start <= x < end for start, end in self.runs) else 210


class LineReplayTests(unittest.TestCase):
    def test_calibration_preserved(self):
        old = baseline("line_before.py.txt")
        for key in (
            "LINE_ROI_BASE",
            "CALIB_CENTER_BASE",
            "SCAN_X_STEP",
            "MIN_LINE_POINTS",
            "MAX_LINE_JUMP_PX",
            "LINE_REACQUIRE_FRAMES",
            "LINE_COAST_MAX_FRAMES",
            "OTSU_SAMPLE_ROI",
            "OTSU_STEP",
            "OTSU_INTERVAL",
            "UART_SEND_INTERVAL_MS",
        ):
            self.assertEqual(getattr(LC, key), old[key], key)

    def test_planar_scan_otsu_and_tracking_match_uploaded_code(self):
        old = baseline("line_before.py.txt")
        tracker = L.LineTracker()
        rng = random.Random(407230)
        for i in range(250):
            x = rng.randrange(60, 530)
            runs = [] if i % 17 < 8 else [(x, x + rng.randrange(15, 100)), (70, 80)]
            frame = Frame(runs)
            old["update_threshold"](frame, 0)
            expected = old["get_line_state"](frame, 640, 480, 0)
            actual = tracker.update(frame, 640, 480, 0)
            self.assertEqual(actual, expected, (i, runs))
            self.assertEqual(tracker.threshold, old["BLACK_GRAY_THRESHOLD"])

    def test_jump_and_coast_boundary_replay_4000_frames(self):
        old = baseline("line_before.py.txt")
        tracker = L.LineTracker()
        rng = random.Random(123)
        for i in range(4000):
            x = None if i % 19 < 8 else rng.choice((100, 105, 110, 320, 500, 505))
            old["get_vertical_line_position_from_gray"] = lambda *args, value=x: value
            expected = old["get_line_state"](None, 640, 480, 0)["line_x"]
            self.assertEqual(tracker.filter_position(x), expected, i)

    def test_interleaved_and_planar_have_identical_luminance(self):
        a, b = L.LineTracker(), L.LineTracker()
        for _ in range(12):
            self.assertEqual(
                a.update(Frame([(280, 350)], 0), 640, 480, 0),
                b.update(Frame([(280, 350)], 1), 640, 480, 1),
            )
        self.assertEqual(a.threshold, b.threshold)

    def test_ndarray_fallback_preserves_actual_headless_threshold(self):
        class ArrayFrame:
            shape = (3, 480, 640)

            def __getitem__(self, index):
                return 20 if 280 <= index[2] < 340 else 210

        old = baseline("line_before.py.txt")
        tracker = L.LineTracker()
        frame = ArrayFrame()
        for _ in range(20):
            old["update_threshold"](frame, 0)
            self.assertEqual(
                tracker.update(frame, 640, 480, 0), old["get_line_state"](frame, 640, 480, 0)
            )
            self.assertEqual(tracker.threshold, old["BLACK_GRAY_THRESHOLD"])
        self.assertFalse(tracker.adaptive_supported)

    def test_otsu_caches_frame_dimensions(self):
        frame = Frame([(200, 280)])
        L.compute_otsu_threshold(frame, LC.OTSU_SAMPLE_ROI, 0)
        self.assertEqual(frame.dimension_calls, 2)

    def test_packet_bytes_match_original_through_sequence_wrap(self):
        old = baseline("line_before.py.txt")["Proto"]()
        new = LP.Proto()
        for i in range(600):
            self.assertEqual(new.error(i - 350, i & 3), old.error(i - 350, i & 3))
            self.assertEqual(new.pong(i, 1), old.pong(i, 1))

    def test_binary_fragmentation_crc_and_noise(self):
        tx = LP.Proto()
        packet = tx._frame(32, b"\x01")
        rx = LP.Proto()
        result = []
        for byte in b"noise" + packet + packet[:-1] + bytes([packet[-1] ^ 1]) + packet:
            result.extend(rx.feed(bytes([byte])))
        self.assertEqual(result, [(32, b"\x01"), (32, b"\x01")])

    def test_ring_event_replay_and_retry_timing(self):
        old = baseline("line_before.py.txt")
        old["SESSION"] = 12
        ring = RT.RingTelemetry()
        ring.reset(12)
        old_uart = types.SimpleNamespace(output=[], write=lambda data: None)
        new_uart = types.SimpleNamespace(output=[], write=lambda data: None)
        old_uart.write = old_uart.output.append
        new_uart.write = new_uart.output.append
        prior = RT.time
        RT.time = types.SimpleNamespace(ticks_diff=lambda a, b: a - b)
        try:
            for now in range(20, 3000, 20):
                color = None if 900 <= now <= 1600 else "R" if now < 1900 else "B"
                self.assertEqual(
                    ring.update_ring_detector(color, now, new_uart),
                    old["update_ring_detector"](color, now, old_uart),
                )
            self.assertEqual(new_uart.output, old_uart.output)
        finally:
            RT.time = prior


class BlockReplayTests(unittest.TestCase):
    def test_sessions_and_samples_match_6000_frames(self):
        old = baseline("block_logic_before.py.txt")["VisionSession"]()
        new = B.VisionSession()
        rng = random.Random(230)
        for i in range(6000):
            now = i * 20
            if i % 150 == 0:
                command = (
                    "$MIDDLE,%d" % (i // 900 + 1)
                    if i % 900 == 0
                    else "$PHASE,%d,%d,%s" % (i // 900 + 1, i // 150 % 6 + 1, "RGB"[i // 150 % 3])
                )
                self.assertEqual(new.command(command, now), old.command(command, now))
            detections = [
                (c, rng.randrange(30, 300), rng.randrange(70, 210), (10, 20, 40, 40))
                for c in "RGB"
                if rng.random() > 0.3
            ]
            a, b = new.update(detections, now), old.update(detections, now)
            self.assertEqual((a.rect, new.encode(a)), (b.rect, old.encode(b)), i)
            self.assertEqual(
                (new.middle.count, new.middle.color, new.taken),
                (old.middle.count, old.middle.color, old.taken),
                i,
            )

    def test_text_overflow_discards_entire_line_then_recovers(self):
        for reader in (CommandLines(), LR.CommandReceiver()):
            self.assertEqual(reader.feed(b"x" * 97 + b"$MIDDLE,9\n"), [])
            self.assertEqual(reader.feed(b"$MID"), [])
            self.assertEqual(reader.feed(b"DLE,10\r\n"), ["$MIDDLE,10"])

    def test_non_ascii_command_cannot_be_silently_repaired(self):
        reader = CommandLines()
        self.assertEqual(reader.feed(b"$MID\xffDLE,2\n"), [])
        self.assertEqual(reader.feed(b"$MIDDLE,3\n"), ["$MIDDLE,3"])

    def test_selection_ties_retain_first_detection(self):
        first = ("G", 160, 130, (1, 2, 3, 4))
        second = ("R", 160, 140, (5, 6, 7, 8))
        self.assertIs(B._rightmost([first, second]), first)


def hardware_functions(extra):
    path = ROOT / "block_detect/main.py"
    tree = ast.parse(path.read_text())
    nodes = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
    env = {"C": BC, "VisionSession": B.VisionSession, "CommandLines": CommandLines}
    env.update(extra)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec"), env)
    return env


class HardwareAdapterTests(unittest.TestCase):
    def test_headless_boot_keeps_channels_without_allocating_osd(self):
        calls = []

        class Sensor:
            def __init__(self, **kwargs):
                calls.append(("sensor", kwargs))

            def reset(self):
                pass

            def set_framesize(self, **kwargs):
                calls.append(("size", kwargs))

            def set_pixformat(self, *args, **kwargs):
                calls.append(("format", args, kwargs))

            def run(self):
                calls.append(("run",))

            def stop(self):
                calls.append(("stop",))

            def snapshot(self, **kwargs):
                return types.SimpleNamespace(to_numpy_ref=lambda: "pixels")

        path = ROOT / "line_follow/boot.py"
        tree = ast.parse(path.read_text())
        node = next(n for n in tree.body if isinstance(n, ast.ClassDef))
        env = {
            "Sensor": Sensor,
            "nn": types.SimpleNamespace(shrink_memory_pool=lambda: None),
            "CAM_CHN_ID_1": 1,
            "CAM_CHN_ID_2": 2,
            "PIXEL_FORMAT_YUV_SEMIPLANAR_420": 10,
            "PIXEL_FORMAT_RGB_565": 11,
            "PIXEL_FORMAT_RGB_888_PLANAR": 12,
            "MediaManager": types.SimpleNamespace(
                init=lambda: calls.append(("media",)), deinit=lambda: calls.append(("media_close",))
            ),
        }
        exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), "exec"), env)
        pipeline = env["HeadlessPipeLine"]()
        pipeline.create([320, 240])
        self.assertIsNone(pipeline.osd_img)
        self.assertEqual(pipeline.get_frame(), "pixels")
        sizes = [call[1] for call in calls if call[0] == "size"]
        self.assertEqual(
            sizes,
            [{"w": 640, "h": 480}, {"w": 320, "h": 240, "chn": 1}, {"w": 640, "h": 480, "chn": 2}],
        )
        pipeline.destroy()
        pipeline.destroy()
        self.assertEqual(calls.count(("stop",)), 1)
        self.assertEqual(calls.count(("media_close",)), 1)

    def test_acquisition_failures_release_resources_once(self):
        for failure in ("reset", "display", "media", "run"):
            calls = []

            def action(name):
                calls.append(name)
                if name == failure:
                    raise RuntimeError(name)

            class Sensor:
                RGB565 = 1

                def __init__(self, **kwargs):
                    calls.append("sensor")

                def reset(self):
                    action("reset")

                def set_framesize(self, **kwargs):
                    pass

                def set_pixformat(self, *args, **kwargs):
                    pass

                def run(self):
                    action("run")

                def stop(self):
                    calls.append("stop")

            class Pins:
                UART1_TXD = 1
                UART1_RXD = 2

                def set_function(self, *args):
                    pass

            display = types.SimpleNamespace(
                ST7701=1,
                init=lambda **kwargs: action("display"),
                deinit=lambda: calls.append("display_close"),
            )
            display.init = lambda *args, **kwargs: action("display")
            media = types.SimpleNamespace(
                init=lambda: action("media"), deinit=lambda: calls.append("media_close")
            )
            env = hardware_functions(
                {
                    "Sensor": Sensor,
                    "FPIOA": Pins,
                    "UART": lambda *args: object(),
                    "Display": display,
                    "MediaManager": media,
                    "CAM_CHN_ID_0": 0,
                }
            )
            with self.assertRaisesRegex(RuntimeError, failure):
                env["create_hardware"]()
            self.assertEqual(calls.count("stop"), 1)
            self.assertEqual(calls.count("display_close"), int(failure != "reset"))
            self.assertEqual(calls.count("media_close"), int(failure in ("media", "run")))

    def test_cleanup_continues_when_sensor_stop_fails(self):
        calls = []

        def stop():
            raise RuntimeError("stop")

        env = hardware_functions(
            {
                "Display": types.SimpleNamespace(deinit=lambda: calls.append("display")),
                "MediaManager": types.SimpleNamespace(deinit=lambda: calls.append("media")),
            }
        )
        with self.assertRaisesRegex(RuntimeError, "stop"):
            env["close_hardware"](types.SimpleNamespace(stop=stop))
        self.assertEqual(calls, ["display", "media"])

    def test_runtime_copy_policy_and_shutdown(self):
        for display_enabled in (False, True):
            clock = types.SimpleNamespace(now=0)
            counts = {"copy": 0, "stop": 0, "display": 0, "media": 0, "draw": 0}
            output = []

            class Image:
                def copy(self):
                    counts["copy"] += 1
                    return self

            class Sensor:
                def snapshot(self, **kwargs):
                    return Image()

                def stop(self):
                    counts["stop"] += 1

            uart = types.SimpleNamespace(
                read=lambda: None, write=lambda data: output.append(data) or len(data)
            )

            class Log:
                def __init__(self, *args):
                    pass

                def event(self, *args):
                    pass

                def flush(self, **kwargs):
                    pass

                def sample(self, *args):
                    pass

            def exitpoint(*args):
                if args:
                    return
                clock.now += 20
                if clock.now > 100:
                    raise StopIteration()

            config = types.SimpleNamespace(
                **{name: getattr(BC, name) for name in dir(BC) if name.isupper()}
            )
            config.DISPLAY_ENABLED = display_enabled
            env = hardware_functions(
                {
                    "C": config,
                    "VisionLog": Log,
                    "os": types.SimpleNamespace(exitpoint=exitpoint, EXITPOINT_ENABLE=1),
                    "time": types.SimpleNamespace(
                        ticks_ms=lambda: clock.now, ticks_diff=lambda a, b: a - b
                    ),
                    "CAM_CHN_ID_0": 0,
                    "Display": types.SimpleNamespace(
                        deinit=lambda: counts.__setitem__("display", counts["display"] + 1)
                    ),
                    "MediaManager": types.SimpleNamespace(
                        deinit=lambda: counts.__setitem__("media", counts["media"] + 1)
                    ),
                }
            )
            env["create_hardware"] = lambda: (Sensor(), uart)
            env["detect_blocks"] = lambda img: []
            env["draw_sample"] = lambda *args: counts.__setitem__("draw", counts["draw"] + 1)
            with self.assertRaises(StopIteration):
                env["main"]()
            self.assertEqual(counts["copy"], 5 if display_enabled else 0)
            self.assertEqual(counts["draw"], 5 if display_enabled else 0)
            self.assertEqual((counts["stop"], counts["media"]), (1, 1))
            self.assertEqual(counts["display"], int(display_enabled))
            self.assertEqual(len(output), 5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
