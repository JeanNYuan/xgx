> 历史文件原文。里面的USART1用途、轮序、起步段和轮速闭环等描述与当前工程不一致，不应用于现车接线和调参。

# STM32F4 电控工程

## 工程来源

来自电控提供的 `xiaogongxun.zip`（Core + 完整 Drivers/HAL/CMSIS + MDK-ARM Keil 工程 + CubeMX/VSCode 配置）。**本次改动只涉及 Core 下 4 个文件**：

| 文件 | 本次改动 |
|---|---|
| `Core/Src/chassis.c` | 补 STM32 侧速度闭环 + 里程计 |
| `Core/Inc/chassis.h` | 新增里程计/闭环接口声明 |
| `Core/Src/line_follow.c` | 忽略十字 + 上电起步直行段 |
| `Core/Inc/line_follow.h` | 新增 LAUNCH 状态、起步参数宏、cross_events |

其余文件（`main.c`、`zdt42_can.c`、`can.c`、`key.c`、`usart.c`、`can_bench.c` 等）保持电控原样。

## 本次改动的三个功能

### 1. 补全闭环（原来是开环）

原来 STM32 只发 `ZDT42_SPEED` 指令、忽略电机回传状态。现在：

- 每轮用 `zdt42_status[].speed_rpm` 与指令值做 **PI 闭环**（两者同在电机坐标系，`motor_sign` 已在逆运动学处理过）。
- 用 `position_deg` 累加每轮行程，逆解出车体里程计 `(x, y, θ)`。
- 反馈超过 `CHASSIS_FB_MAX_AGE_MS` 未更新 → 积分清零、退回开环。

### 2. 忽略十字

十字帧（STEER bit0 与 `$CROSS,n`）只累加 `cross_events`，**不再停机**；带十字标志的 STEER 照常驱动。K230 十字时发 `steer=0`，车自然直行穿过。丢线、`$STOP`、超时保护不变。

### 3. 上电起步直行段

新增 `LINE_FOLLOW_LAUNCH` 状态：上电先直行 180mm（80mm/s），里程计判定，4s 超时兜底；完成立即发 `$RUN` 进入视觉循线。

## 调参宏清单

| 宏 | 文件 | 默认 | 作用 |
|---|---|---|---|
| `CHASSIS_SPEED_KP` | `chassis.c` | 1.5 | 速度环比例，先调这个 |
| `CHASSIS_SPEED_KI` | `chassis.c` | 0.4 | 速度环积分，P 稳后再加 |
| `CHASSIS_SPEED_I_LIMIT` | `chassis.c` | 300 | 积分限幅（RPM 等效） |
| `CHASSIS_FB_MAX_AGE_MS` | `chassis.c` | 250 | 反馈超时阈值，超过退回开环 |
| `CHASSIS_CLOSE_LOOP` | `chassis.c` | 1 | 设 0 完全退回原开环 |
| `LINE_FOLLOW_LAUNCH_ENABLE` | `line_follow.h` | 1 | 设 0 跳过起步段 |
| `LINE_FOLLOW_LAUNCH_DISTANCE_MM` | `line_follow.h` | 180.0f | 起步距离 |
| `LINE_FOLLOW_LAUNCH_SPEED_MM_S` | `line_follow.h` | 80.0f | 起步速度 |
| `LINE_FOLLOW_LAUNCH_TIMEOUT_MS` | `line_follow.h` | 4000U | 起步超时兜底 |

## 编译（Windows Keil）

- 用 Keil 打开 `MDK-ARM/xiaogongxun.uvprojx`（`.uvoptx`、`.mxproject`、`.ioc`、`.vscode` 配置都在）。
- 库文件已齐：`Drivers/STM32F4xx_HAL_Driver`（HAL 驱动）、`Drivers/CMSIS`（含 `Device/ST/STM32F4xx/Include/stm32f407xx.h`）、`MDK-ARM/startup_stm32f407xx.s`。**不需要额外补库**。
- 本次只做了 `arm-none-eabi-gcc -fsyntax-only` 语法校验（通过），**未做完整 Keil 链接**，编译结果以 Keil 为准。

## 实车调试顺序

1. Keil 打开工程、编译烧录（库已齐，无需补 HAL）。
2. 先设 `CHASSIS_SPEED_KP = 0` 跑一次开环基线，确认车能直行。
3. 恢复 KP，检查 `speed_rpm` 符号：若越纠越偏/抖振，先退回开环再查符号（不要直接堆参数）。
4. 实测起步 180mm 实际走多远，调 `LINE_FOLLOW_LAUNCH_DISTANCE_MM`。
5. 调 KP、再加 KI，跑循线。
6. 循线稳定后，若要恢复"十字停机 → 物块搬运"流程，需回退忽略十字的改动并重新联调两板时序。

## 硬件配置回顾

- USART1：PB6=TX / PB7=RX，115200，接 K230。
- CAN1：1Mbps，接 4 个 ZDT X42S 闭环步进电机，地址 1~4。
- 轮序实测：`FL=2, RL=1, FR=3, RR=4`；`motor_sign = {+1,+1,-1,-1}`。
- KEY0：锁死禁用电机（急停）。
- 若串口无数据：先查 TX/RX 是否接反（之前踩过）。


## 新增双舵机调试（2026-12-01）

HX-06L(ID7)与HTS-01A(ID8)各接BusLinker V3.0，分别使用UART4 PC10/PC11和USART6 PC6/PC7。上位机增加“舵机”页。完整步骤见[舵机接线与上位机调试](舵机接线与上位机调试.md)。
