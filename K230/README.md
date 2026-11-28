# K230 双板源码

两块独立的 K230 设备，各跑一个 App，**都用 UART1（FPIOA 9=TX / 10=RX，115200 8N1）**。

| 子目录 | 角色 | 主控指令 |
|---|---|---|
| `line_follow/` | 循线板 | `$RUN` / `$STOP` |
| `block_detect/` | 物块板 | `$PHASE,1..6` / `$STOP` |

## 上电行为

两板上电都**默认待命**：不采图、不识别、不发数据。主控发指令才动。

## 部署约定

- 循线：`line_follow/app.py` → 循线卡 `apps/line_follow/app.py`
- 物块：`block_detect/app.py` → 物块卡 `apps/block_detect/app.py`
- 画面：640×480 RGB565，PipeLine `chn1` 给视觉算法
- 部署脚本见 `launcher/deploy_v9_gui.sh`，挂载点按实际 SD 卡改

## 重要约定（别踩坑）

- **不要用 UART2**，两板统一第一组串口 UART1。
- **不要做介绍页**，`initialize()` 里直接 `_on_start(None)`，点进去就跑。
- 准心在画面正中 **(320,240)**；物块阶段颜色随机取最右未扫块，圆环阶段固定蓝/红/绿。
- AI kmodel 全部砍掉，SD 卡不需要模型目录。
- `reference/` 里的都是历史版本，**仅供算法参考，不要直接部署**。
- 循线转向值由 K230 算好，电控直接执行；电控不要二次乘系数。

## 协议

完整版见 `docs/【电控对接】K230双板串口协议.md`，总览见包根目录 `交接说明.md` 第 5 节。
