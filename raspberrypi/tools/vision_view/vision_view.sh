#!/usr/bin/env bash
# 双击“视觉画面”图标时执行：用默认浏览器打开树莓派的 MJPEG 页面。
#
# 想换地址：改下面两行的默认值，或者启动前设置环境变量：
#     VISION_HOST=100.68.112.44 VISION_PORT=8081 bash vision_view.sh
#
# 只有页面开着时 vision_node 才会编码推流；关掉标签页就自动停。

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# install.sh 会把地址写进 vision_view.conf；有就用它，没有就用默认值。
if [ -f "$HERE/vision_view.conf" ]; then
    set -a
    . "$HERE/vision_view.conf"
    set +a
fi

HOST="${VISION_HOST:-100.68.112.44}"
PORT="${VISION_PORT:-8081}"
URL="http://${HOST}:${PORT}/"

# 先探一下，连不上就弹个通知说明原因；浏览器仍然打开，
# 等树莓派启动/重连好之后页面会自己重试。
if command -v curl >/dev/null 2>&1; then
    if ! curl -fsS --max-time 2 "${URL}status.json" >/dev/null 2>&1; then
        if command -v notify-send >/dev/null 2>&1; then
            notify-send "视觉画面" \
                "连不上 ${URL}。检查：树莓派上 vision_node 在跑吗？tailscale 在线吗？" \
                2>/dev/null || true
        fi
    fi
fi

if command -v xdg-open >/dev/null 2>&1; then
    exec xdg-open "$URL"
elif command -v firefox >/dev/null 2>&1; then
    exec firefox "$URL"
elif command -v chromium >/dev/null 2>&1; then
    exec chromium "$URL"
else
    echo "没有找到浏览器，请手动打开：$URL"
    exit 1
fi
