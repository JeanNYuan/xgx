# K230 启动器与部署脚本

| 文件 | 用途 |
|---|---|
| `main.py` | K230 启动器：开机按住板载 KEY 进亚博原厂界面，正常上电跑循线 |
| `deploy_v9_gui.sh` | v9-slim 部署脚本 |

## 部署注意

- 脚本里的 SD 卡挂载点需按实际机器改（原为 `/run/media/jean/SDCARD`）。
- 循线 App 写到 `apps/line_follow/app.py`，物块 App 写到 `apps/block_detect/app.py`。
- 卡的正确布局是 110MB 裸固件区 + BIN 10MB + SDCARD 500MB + 占位区；**单 FAT32 会导致卡无法启动**（踩过坑）。
- K230 侧砍掉 AI kmodel，SD 卡**不需要模型目录**。

## 说明

启动器属于 launcher 层，App 本身通过 BaseApp 直接启动、不经过介绍页。`main_launcher_v2.py` 是早期版本，在 `../reference/` 里。
