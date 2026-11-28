# 历史版本 / 参考项目（只读参考，勿部署）

| 文件 | 来源 | 说明 |
|---|---|---|
| `refcar_main.py` | `refcar/src/main.py` | 参考项目原版，1085 行，算法起点 |
| `standalone_main.py` | `standalone/main.py` | 独立自启版 v8，脱离亚博 launcher；早期用 UART2 |
| `line_follow_yahboom.py` | 根目录同名文件 | 早期循线 Demo，UART2、state 定义与 v9 不同 |
| `main_launcher_v2.py` | 根目录同名文件 | 早期启动器，修过按键双重检测 bug |

**用途**：查算法思路、对比历史实现。不要直接部署到卡上。

原项目的 `model/`（15MB）、`versions/`、`assets/`、`docs/`、`.git/` 已从交接包剔除；如需查阅回原工作区 `k230_line_follow/refcar/`。

**版本演进要点**：
- 早期版本用 **UART2**（FPIOA 11/12），后来统一改成 **UART1**（9/10）。
- 早期有介绍页/多版本入口，后来删掉，`initialize()` 直接 `_on_start(None)`。
- 早期带 UI 层（LVGL/image），v9-slim 用 BaseApp 外壳 + 简化显示。
