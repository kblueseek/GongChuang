#!/usr/bin/env bash
# 一次性安装：在 PC 的应用列表和桌面上放一个“视觉画面”图标。
#
# 用法：
#     bash install.sh                       # 默认 100.68.112.44:8081（tailscale）
#     bash install.sh 10.126.x.x 8081       # 想用别的地址/端口
#
# 只是装快捷方式，不改系统任何配置。

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOST="${1:-100.68.112.44}"
PORT="${2:-8081}"

chmod +x "$HERE/vision_view.sh"

ICON_DIR="$HOME/.local/share/icons/hicolor/scalable/apps"
APP_DIR="$HOME/.local/share/applications"
mkdir -p "$ICON_DIR" "$APP_DIR"
cp -f "$HERE/vision-stream.svg" "$ICON_DIR/vision-stream.svg"

# 把 host/port 写进一个小的启动配置，桌面快捷方式只调 vision_view.sh，
# 以后改地址只需要改这个文件，不用重新装。
cat > "$HERE/vision_view.conf" <<EOF
# 视觉画面快捷方式用的地址（改完直接重新双击图标即可）
VISION_HOST=$HOST
VISION_PORT=$PORT
EOF

DESKTOP_FILE="$APP_DIR/vision-view.desktop"
cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Type=Application
Version=1.0
Name=视觉画面
Name[en]=Vision Stream
Comment=树莓派视觉 MJPEG 实时画面（关掉页面即停止推流）
Exec=$HERE/vision_view.sh
Icon=$ICON_DIR/vision-stream.svg
Terminal=false
Categories=Development;Electronics;
EOF
chmod +x "$DESKTOP_FILE"

update-desktop-database "$APP_DIR" >/dev/null 2>&1 || true
gtk-update-icon-cache -f -t "$HOME/.local/share/icons/hicolor" >/dev/null 2>&1 || true

DESKTOP_DIR="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
[ -n "$DESKTOP_DIR" ] || DESKTOP_DIR="$HOME/Desktop"
if [ -d "$DESKTOP_DIR" ]; then
    cp -f "$DESKTOP_FILE" "$DESKTOP_DIR/vision-view.desktop"
    chmod +x "$DESKTOP_DIR/vision-view.desktop"
    gio set "$DESKTOP_DIR/vision-view.desktop" metadata::trusted true >/dev/null 2>&1 || true
    echo "桌面快捷方式：$DESKTOP_DIR/vision-view.desktop"
fi

echo "安装完成：视觉画面 -> http://${HOST}:${PORT}/"
echo "改地址：编辑 $HERE/vision_view.conf 后重新双击图标。"
