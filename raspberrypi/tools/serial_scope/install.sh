#!/usr/bin/env bash
# 一次性安装脚本：
#   1. 检查系统里有没有 PyQt6 / numpy；
#   2. 从 PyPI 下载 pyqtgraph（纯 Python 包）到工具目录的 vendor/ 下，
#      不需要 pip、不需要 sudo，也不改系统 Python；
#   3. 装图标和桌面快捷方式，之后在应用列表 / 桌面上点一下就能开。
#
# 用法：bash install.sh

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENDOR="$HERE/vendor"
PY=python3

echo "[1/4] 检查 Python 和图形库……"
command -v "$PY" >/dev/null 2>&1 || {
    echo "没找到 python3，先装：sudo apt install python3"
    exit 1
}
if ! "$PY" -c "import PyQt6, numpy" >/dev/null 2>&1; then
    echo "缺少 PyQt6 或 numpy，先装："
    echo "    sudo apt install python3-pyqt6 python3-numpy"
    exit 1
fi

echo "[2/4] 下载 pyqtgraph / colorama 到 vendor/（第一次需要联网）……"
if [ -d "$VENDOR/pyqtgraph" ] && [ -d "$VENDOR/colorama" ]; then
    echo "    vendor 里的依赖已存在，跳过下载"
else
    mkdir -p "$VENDOR"
    "$PY" - "$VENDOR" <<'PYEOF'
import io
import json
import sys
import urllib.request
import zipfile

vendor = sys.argv[1]

# pyqtgraph 跑起来至少要这两个纯 Python 包：它自己 + colorama。
# 从 PyPI 的 JSON 接口找最新的通用 wheel（名字里带 none-any 的，不挑平台）。
for pkg in ("pyqtgraph", "colorama"):
    with urllib.request.urlopen(
        f"https://pypi.org/pypi/{pkg}/json", timeout=30
    ) as r:
        meta = json.load(r)

    wheel = None
    for f in meta["urls"]:
        name = f["filename"]
        if name.endswith(".whl") and "none-any" in name:
            wheel = f
            break

    if wheel is None:
        print(f"没找到合适的 {pkg} wheel，请手动安装 python3-{pkg}")
        sys.exit(1)

    print(f"    下载 {wheel['filename']} …")
    with urllib.request.urlopen(wheel["url"], timeout=60) as r:
        data = r.read()

    # wheel 就是个 zip，直接解压到 vendor/ 即可
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        z.extractall(vendor)

print("    解压完成")
PYEOF
fi

echo "[3/4] 安装图标和桌面快捷方式……"
ICON_DIR="$HOME/.local/share/icons/hicolor/scalable/apps"
APP_DIR="$HOME/.local/share/applications"
mkdir -p "$ICON_DIR" "$APP_DIR"
cp -f "$HERE/serial-scope.svg" "$ICON_DIR/serial-scope.svg"

DESKTOP_FILE="$APP_DIR/serial-scope.desktop"
cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Type=Application
Version=1.0
Name=串口示波器
Name[en]=Serial Scope
Comment=STM32 调试帧实时波形（工创车）
Exec=$HERE/run.sh
Icon=$ICON_DIR/serial-scope.svg
Terminal=false
Categories=Development;Electronics;
StartupWMClass=serial-scope
EOF
chmod +x "$DESKTOP_FILE"

chmod +x "$HERE/run.sh" "$HERE/install.sh"

update-desktop-database "$APP_DIR" >/dev/null 2>&1 || true
gtk-update-icon-cache -f -t "$HOME/.local/share/icons/hicolor" >/dev/null 2>&1 || true

# 有桌面目录的话，再在桌面上放一个快捷方式（双击就能开）
DESKTOP_DIR="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
[ -n "$DESKTOP_DIR" ] || DESKTOP_DIR="$HOME/Desktop"
if [ -d "$DESKTOP_DIR" ]; then
    cp -f "$DESKTOP_FILE" "$DESKTOP_DIR/serial-scope.desktop"
    chmod +x "$DESKTOP_DIR/serial-scope.desktop"
    # GNOME 要求桌面上的启动器标成“可信”，否则双击会提示不允许启动
    gio set "$DESKTOP_DIR/serial-scope.desktop" metadata::trusted true >/dev/null 2>&1 || true
    echo "    桌面快捷方式：$DESKTOP_DIR/serial-scope.desktop"
fi

echo "[4/4] 自检……"
cd "$HERE"
QT_QPA_PLATFORM=offscreen "$PY" serial_scope.py --selftest

echo
echo "安装完成。"
echo "  · 在应用列表里搜“串口示波器”，或直接双击桌面图标；"
echo "  · 没有硬件想先看效果：打开后勾选“演示模式（无需硬件）”，点“连接”；"
echo "  · 命令行启动：$HERE/run.sh"
echo "  · 卸载：删掉 $VENDOR 和 $DESKTOP_FILE 即可"
