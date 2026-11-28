#!/bin/bash
# ============================================================
# 部署 v9 GUI 版：参考项目算法 + 我们 v7.1 launcher 外壳
# 用法：SD 卡插入电脑后直接 bash deploy_v9_gui.sh
# ============================================================
set -e
S="${S:-/run/media/jean/SDCARD}"
B=/home/jean/WorkBuddy/2026-10-29-11-09-31/k230_line_follow/sd_backup_20261124
R=/home/jean/WorkBuddy/2026-10-29-11-09-31/k230_line_follow

[ -d "$S" ] || { echo "SD 卡未挂载: $S"; exit 1; }

echo "== 1. 恢复出厂 launcher 系统（GUI 的载体）=="
cp $B/boot.py $B/main.py $S/
for d in ybMain libs ybUtils res resources audio configs; do
    mkdir -p $S/$d
    cp -a $B/$d/. $S/$d/
done

echo "== 2. 部署循迹 App（v9 GUI 版）=="
mkdir -p $S/apps/line_follow
cp $R/yahboom_app_ref/app.py $S/apps/line_follow/app.py
cp $B/apps/line_follow/icon.png $S/apps/line_follow/

echo "== 3. launcher 只加载循迹 =="
echo '{"line_follow": 14}' > $S/configs/app_order.json

sync
echo "== 完成，校验 =="
md5sum $S/apps/line_follow/app.py $R/yahboom_app_ref/app.py
ls -lh $S/ $S/apps/line_follow/
