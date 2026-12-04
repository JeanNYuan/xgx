# XGX GNU cross-build support

Verified on 2026-12-04, Linux x86_64, ARM GNU GCC 12.2.1 / binutils 2.40 / Newlib 3.3.

Copy the GCC directory into STM32_ElectricControl beside Core, Drivers and MDK-ARM.

```sh
python3 GCC/install_toolchain.py /absolute/path/to/arm-toolchain
export ARM_GCC_BIN=/absolute/path/to/arm-toolchain/root/usr/bin
python3 GCC/build.py ROBOT_MISSION
python3 GCC/build.py --all
```

build.py reads the current .uvprojx source membership, group/file exclusions,
include paths and defines each time. It deduplicates source entries, uses the
bundled ST CMSIS GCC startup, and adds only GNU runtime/linker support. It does
not rewrite application sources or the Keil project. Compiler flags use the GNU
library ABI (default enum/wchar widths), hard float Cortex-M4F and -Os; they are
not a bitwise or ABI-equivalent Keil build. No precompiled Keil objects are linked.
If future targets add file-specific options, libraries, a different MCU, or a
custom memory map, extend the GNU adapter before relying on that target.

All nine current targets compiled and linked. ELF architecture, hard-float ABI,
initial SP and reset-vector addresses checked. HEX/BIN generated. Main target
ROBOT_MISSION: Flash region 100648 bytes; RAM region 21232 bytes, including a
reserved 1 KiB heap and 4 KiB stack. RAM allocation conservatively uses the first
112 KiB bank from the existing project. This is static placement validation,
not measured runtime stack use or hardware testing. No device was flashed.

Warnings: 31 across all nine builds: repeated unused Banks parameters in the ST
HAL, and pointer versus array declaration warnings in Mission_Command and
PolarAlign_Command. No compiler or linker errors in the final full build.

Original 17 Python perception tests and the existing native C flow/pickup
regressions passed. Those host tests do not replace hardware validation.

The packaged ELF/HEX/BIN files are GNU verification artifacts, not replacements
for an already validated Keil firmware without testing on the actual robot.
