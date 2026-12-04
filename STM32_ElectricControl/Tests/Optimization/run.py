#!/usr/bin/env python3
"""Run current-source regressions and native actuator-trace equivalence.

Requires host gcc and Python; --cross additionally builds all nine ARM targets.
LeakSanitizer is disabled in traced containers; ASan/UBSan remain enabled.
"""
from pathlib import Path
import hashlib
import os
import subprocess
import sys
import tempfile

PROJECT = Path(__file__).resolve().parents[2]
ROOT = PROJECT.parent
TESTS = PROJECT / "Tests"
INC = ["-I" + str(TESTS / "Hiwonder"), "-I" + str(PROJECT / "Core/Inc")]
FLAGS = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-DZDT42_VISION_TARGET"]


def run(command, **kwargs):
    return subprocess.run(list(map(str, command)), check=True, text=True, **kwargs)


def compile_run(harness, sources, output, sanitizer=False):
    flags = ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"] if sanitizer else []
    run(["gcc", *FLAGS, *flags, *INC, "-x", "c", harness, *sources, "-lm", "-o", output])
    environment = dict(os.environ)
    environment["ASAN_OPTIONS"] = "detect_leaks=0"
    return run([output], capture_output=True, env=environment).stdout


def trace_harness(name, destination):
    text = (TESTS / "Refactor" / f"{name}-test.c").read_text()
    if name == "flow":
        text = text.replace(
            "void Chassis_Stop(void){velocity=(ChassisVelocity){0};}",
            'void Chassis_Stop(void){printf("STOP %u\\n",tick);velocity=(ChassisVelocity){0};}',
        )
        text = text.replace(
            "velocity=*v;motion_commands++;return true;",
            'velocity=*v;motion_commands++;printf("MOVE %u %a %a %a\\n",tick,(double)v->vx,(double)v->vy,(double)v->omega);return true;',
        )
        text = text.replace(
            "(void)rpm;(void)pulses;(void)acc;assert(id==6);",
            'printf("AXIS %u %u %u %d %d %u\\n",tick,(unsigned)a,id,rpm,pulses,acc);assert(id==6);',
        )
        text = text.replace(
            "LineFollow_Update();}",
            'LineFollow_Update();printf("STATUS %u %u %u %u %u %u\\n",tick,control_mode.mode,control_mode.stage,control_mode.reason,block_vision.phase,line_follow.state);}',
        )
    else:
        text = text.replace(
            "PickupCycle_Update();}",
            'PickupCycle_Update();printf("PICKUP %u %u %u %u %u %u %u %a %a %a\\n",tick,pickup_cycle.state,pickup_cycle.step,pickup_cycle.wait_ms,pickup_cycle.inventory,commands,stops,(double)dm4310.position_rad,(double)zdt42_status[4].position_deg,(double)zdt42_status[5].position_deg);}',
        )
    destination.write_text(text)


def main():
    run([sys.executable, "-B", "-m", "unittest", "discover", "-s", ROOT / "K230/tests", "-v"])
    run([sys.executable, "-B", TESTS / "Refactor/vision-test.py"])
    with tempfile.TemporaryDirectory(prefix="xgx-optimization-") as directory:
        temp = Path(directory)
        groups = {
            "flow": ["control_mode", "block_vision", "vision_protocol", "line_follow", "pid"],
            "pickup": ["pickup_cycle"],
        }
        for name, units in groups.items():
            harness = temp / (name + "-trace.c")
            trace_harness(name, harness)
            current = [PROJECT / "Core/Src" / f"{unit}.c" for unit in units]
            before = [
                (
                    TESTS / "Optimization/fixtures" / f"{unit}_before.c.inc"
                    if unit != "pid"
                    else PROJECT / "Core/Src/pid.c"
                )
                for unit in units
            ]
            baseline = compile_run(harness, before, temp / (name + "-before"))
            actual = compile_run(harness, current, temp / (name + "-after"), sanitizer=True)
            if baseline != actual:
                (temp / (name + "-before.log")).write_text(baseline)
                (temp / (name + "-after.log")).write_text(actual)
                # Report the first mismatch before the temporary directory exits.
                for i, (a, b) in enumerate(zip(baseline.splitlines(), actual.splitlines())):
                    if a != b:
                        raise AssertionError(f"{name} trace mismatch line {i}: {a!r} != {b!r}")
                raise AssertionError(f"{name} trace length mismatch")
            print(
                f"PASS {name}: {len(actual.splitlines())} identical trace lines; sha256={hashlib.sha256(actual.encode()).hexdigest()}"
            )
        sources = [PROJECT / "Core/Src/vision_protocol.c"]
        print(
            compile_run(
                TESTS / "Optimization/protocol-test.c", sources, temp / "protocol", sanitizer=True
            ),
            end="",
        )
        # Additional malformed-UART integration tests reuse the existing harness
        # stubs, while exercising the actual current controllers and UART callbacks.
        harness = temp / "uart-edge.c"
        original = (TESTS / "Refactor/flow-test.c").read_text()
        start = original.index("int main(void)")
        original = original[:start] + (TESTS / "Optimization/uart-edge-main.c.inc").read_text()
        # The unused original scenario helpers remain compiled with all warnings.
        original = original.replace(
            "static void approach(void)", "static void __attribute__((unused)) approach(void)"
        )
        original = original.replace(
            "static void align_block(void)", "static void __attribute__((unused)) align_block(void)"
        )
        original = original.replace(
            "static void wait_then_follow(void)",
            "static void __attribute__((unused)) wait_then_follow(void)",
        )
        original = original.replace(
            "static void feed_line(void)", "static void __attribute__((unused)) feed_line(void)"
        )
        harness.write_text(original)
        print(
            compile_run(
                harness,
                [PROJECT / "Core/Src" / f"{u}.c" for u in groups["flow"]],
                temp / "uart-edge",
                sanitizer=True,
            ),
            end="",
        )
    if "--cross" in sys.argv:
        run([sys.executable, "-B", PROJECT / "GCC/build.py", "--all"])


if __name__ == "__main__":
    main()
