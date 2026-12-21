#!/usr/bin/env bash
# 桌面快捷方式点开后实际执行的就是这个脚本。
# 它做的事情很简单：切到脚本所在目录，用系统的 python3 启动主程序。
# 依赖（pyqtgraph）在 install.sh 里已经放到同目录的 vendor/ 下了。

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ ! -d "$HERE/vendor/pyqtgraph" ]; then
    echo "还没安装依赖，先在终端运行：bash $HERE/install.sh" >&2
    # 从桌面点开时没有终端，弹个通知总比什么都不发生强
    if command -v notify-send >/dev/null 2>&1; then
        notify-send "串口示波器" "还没安装依赖，请先在终端运行 install.sh"
    fi
    exit 1
fi

cd "$HERE"
exec python3 "$HERE/serial_scope.py" "$@"
