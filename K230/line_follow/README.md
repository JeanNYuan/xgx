# 循线板 v9-slim

## 文件

| 文件 | 用途 |
|---|---|
| `app.py` | **最终部署版**。v9-slim，来自原 `yahboom_app_ref/app.py` |
| `app_v7_legacy.py` | v7.1 自研算法备份，仅作保全，**勿部署** |

## 关键参数（`app.py` 顶部）

- `STEER_P = 12` —— **唯一整定参数**。steer = 平滑误差 × 12，限幅 ±1000；满屏偏差约 ±960。嫌太灵/太钝只改这里，电控不要二次乘系数。
- `CROSS_HOLD_MS = 200` —— 横线连续保持 200ms 才认定为十字。
- `UART_SEND_INTERVAL_MS = 20` —— STEER 帧每 20ms 一帧。
- `UART1` FPIOA 9=TX / 10=RX，115200。

## 协议行为

- 收到 `$RUN\n`：开始/继续循线；`$STOP\n`：停机待命。
- 运行时发 `AA 55 03 22 SEQ steer_L steer_H flags CRC8`（9 字节）。
  - `steer` int16，负=左、正=右、0=直行。
  - `flags` bit0=十字，bit1=丢线。
  - CRC8 poly=0x07 init=0x00，覆盖 LEN~PAYLOAD（6 字节）。
- 十字：连续 200ms 确认后发 `$CROSS,<n>\n` + 一帧 `steer=0,bit0=1`，K230 随后**自停机**。

**注意**：K230 侧十字逻辑未改；但 STM32 电控当前 build 已改成**忽略十字**（只计数不停机，照常直行穿过）。这是当前阶段"先跑通循线"的刻意选择，详见根目录 `交接说明.md` 第 6.2 节。

## 状态机

`WAIT_STREAM → TRACKING`，丢线/超时/未就绪时停车保护。默认上电待命，不发 STEER。

## 部署

写到循线卡 `apps/line_follow/app.py`。参考 `../launcher/deploy_v9_gui.sh`，注意按实际挂载点修改。
