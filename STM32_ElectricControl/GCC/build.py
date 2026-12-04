#!/usr/bin/env python3
"""GNU cross-build using source membership and defines from the Keil project.

Usage: ARM_GCC_BIN=/path/to/bin python3 GCC/build.py [TARGET ...]
The Keil project and production sources remain unchanged.
"""
import concurrent.futures
import os
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
MDK = ROOT / "MDK-ARM"
BIN = Path(os.environ.get("ARM_GCC_BIN", ""))


def tool(name):
    name = "arm-none-eabi-" + name
    candidate = BIN / name
    return str(candidate.resolve()) if candidate.is_file() else (shutil.which(name) or name)


def included(node, kind):
    return node.findtext(f"{kind}Option/CommonProperty/IncludeInBuild") != "0"


def run(args):
    result = subprocess.run(args, capture_output=True, text=True)
    if result.stdout:
        print(result.stdout, end="")
    if result.stderr:
        print(result.stderr, end="", file=sys.stderr)
    if result.returncode:
        raise RuntimeError("Command failed: " + " ".join(args))


def build(target):
    name = target.findtext("TargetName")
    output = ROOT / "GCC" / "build" / name
    output.mkdir(parents=True, exist_ok=True)
    controls = target.find(".//Cads/VariousControls")
    flags = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
             "-std=c99", "-Os", "-g3", "-ffunction-sections", "-fdata-sections",
             "-Wall", "-Wextra"]
    flags += ["-D" + d.strip() for d in controls.findtext("Define", "").split(",") if d.strip()]
    flags += ["-I" + str((MDK / p.replace("\\", "/")).resolve())
              for p in controls.findtext("IncludePath", "").split(";") if p]
    # Debian packages extracted without root have a different header layout.
    prefix = Path(tool("gcc")).parent.parent
    headers = prefix / "include" / "newlib"
    if headers.is_dir():
        flags += ["-isystem", str(headers)]
    sources = []
    for group in target.findall("./Groups/Group"):
        if not included(group, "Group"):
            continue
        for file in group.findall("./Files/File"):
            if not included(file, "File"):
                continue
            path = (MDK / file.findtext("FilePath").replace("\\", "/")).resolve()
            if path.name == "startup_stm32f407xx.s":
                path = ROOT / "Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/gcc/startup_stm32f407xx.s"
            if path.suffix.lower() in (".c", ".s") and path not in sources:
                sources.append(path)
    sources.append(ROOT / "GCC/runtime.c")
    objects = [output / (str(i) + "_" + p.stem + ".o") for i, p in enumerate(sources)]
    def compile_one(pair):
        source, obj = pair
        run([tool("gcc"), *flags, "-c", str(source), "-o", str(obj)])
    with concurrent.futures.ThreadPoolExecutor(max_workers=min(8, os.cpu_count() or 1)) as pool:
        list(pool.map(compile_one, zip(sources, objects)))
    elf = output / (name + ".elf")
    run([tool("gcc"), *flags, "--specs=nosys.specs", "-nostartfiles",
         "-T", str(ROOT / "GCC/STM32F407ZG.ld"),
         "-Wl,--gc-sections,--print-memory-usage,-Map=" + str(output / (name + ".map")),
         *map(str, objects), "-Wl,--start-group", "-lc", "-lm", "-lnosys", "-Wl,--end-group",
         "-o", str(elf)])
    for fmt, suffix in [("ihex", "hex"), ("binary", "bin")]:
        run([tool("objcopy"), "-O", fmt, str(elf), str(elf.with_suffix("." + suffix))])
    run([tool("size"), str(elf)])
    print(f"PASS {name}: {len(sources)} sources -> {elf}")


if __name__ == "__main__":
    targets = ET.parse(MDK / "xiaogongxun.uvprojx").getroot().findall("./Targets/Target")
    requested = sys.argv[1:] or ["ROBOT_MISSION"]
    if requested == ["--all"]:
        requested = [t.findtext("TargetName") for t in targets]
    by_name = {t.findtext("TargetName"): t for t in targets}
    for name in requested:
        if name not in by_name:
            raise SystemExit(f"Unknown target: {name}; available: {', '.join(by_name)}")
        build(by_name[name])
