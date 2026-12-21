#!/usr/bin/env bash
# 把树莓派 WiFi 调成「低延迟、高吞吐」，并**永久关闭省电**。
#
# 用法（需要 root；不会断网，跑完 SSH/VNC 连接不受影响）：
#     sudo bash scripts/tune_wifi.sh            # 默认 wlan0
#     sudo bash scripts/tune_wifi.sh wlan1
#
# 做的事：
#   1. 当前会话立刻关掉 WiFi 省电（延迟抖动的大头，50Hz 遥测最怕这个）；
#   2. NetworkManager 全局默认改成 wifi.powersave=2（关）——重启/换网络也不会再开；
#   3. 当前活动连接也显式设成 2（优先级高于全局默认）；
#   4. 装一个 NetworkManager dispatcher：每次 wlan 起来都再关一次，
#      防止驱动/固件在漫游时偷偷打开；
#   5. 把发射功率拉到法规允许的最大值（CN 5725-5850MHz 允许 33dBm；
#      驱动自己可能封顶在 31dBm，封了就保持自动，别硬改）。
#
# 注意：信道宽度（20/40/80MHz）是 AP 侧决定的，客户端改不了。
# 带宽对 ROS 遥测不是瓶颈，真正影响手感的是省电带来的 100~300ms 抖动。

set -eo pipefail

IFACE="${1:-wlan0}"

if [ "$(id -u)" -ne 0 ]; then
    echo "[!] 需要 root：sudo bash $0 ${IFACE}" >&2
    exit 1
fi

if ! ip link show "$IFACE" >/dev/null 2>&1; then
    echo "[!] 找不到网卡 $IFACE" >&2
    exit 1
fi

NM_CONF=/etc/NetworkManager/conf.d/99-wifi-powersave-off.conf
OLD_CONF=/etc/NetworkManager/conf.d/default-wifi-powersave-on.conf
DISPATCH=/etc/NetworkManager/dispatcher.d/99-wifi-powersave-off

echo "==> 1/5 当前会话立刻关闭省电"
iw dev "$IFACE" set power_save off
iw dev "$IFACE" get power_save

echo "==> 2/5 NetworkManager 全局默认 wifi.powersave=2（disable）"
install -d /etc/NetworkManager/conf.d
if [ -f "$OLD_CONF" ] && ! grep -q 'wifi\.powersave *= *2' "$OLD_CONF"; then
    BACKUP="${OLD_CONF}.bak-$(date +%Y%m%d-%H%M%S)"
    cp -a "$OLD_CONF" "$BACKUP"
    echo "    已备份原配置到 $BACKUP"
    printf '%s\n' \
        '[connection]' \
        '# 2 = disable（永久关闭 WiFi 省电）' \
        'wifi.powersave = 2' > "$OLD_CONF"
fi
printf '%s\n' \
    '[connection]' \
    '# 2 = disable（永久关闭 WiFi 省电）；99-* 后加载，覆盖前面的默认值' \
    'wifi.powersave = 2' > "$NM_CONF"
chmod 644 "$NM_CONF"
if [ -f "$OLD_CONF" ]; then chmod 644 "$OLD_CONF"; fi

echo "==> 3/5 当前活动连接也显式设为 2"
CONN="$(nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null \
        | awk -F: -v d="$IFACE" '$2==d {print $1; exit}')"
if [ -n "$CONN" ]; then
    nmcli connection modify "$CONN" 802-11-wireless.powersave 2
    echo "    连接 '$CONN' -> wifi.powersave=2"
else
    echo "    [!] $IFACE 上没有活动连接，跳过（全局默认已经覆盖）"
fi

echo "==> 4/5 安装 NetworkManager dispatcher（每次 wlan up 再关一次）"
cat > "$DISPATCH" <<'EOF'
#!/bin/sh
# 每次无线连接 up 时关掉省电；由 NetworkManager 以 root 执行。
IFACE="$1"
ACTION="$2"
[ "$ACTION" = "up" ] || exit 0
case "$IFACE" in
    wlan*|wl*) iw dev "$IFACE" set power_save off >/dev/null 2>&1 || true ;;
esac
exit 0
EOF
chown root:root "$DISPATCH"
chmod 755 "$DISPATCH"

# 重新加载 NetworkManager 配置（不重启服务、不断网）
nmcli general reload conf >/dev/null 2>&1 || systemctl reload NetworkManager || true
iw dev "$IFACE" set power_save off

echo "==> 5/5 发射功率"
BEFORE="$(iw dev "$IFACE" info | awk '/txpower/ {print $2}')"
echo "    当前 txpower=${BEFORE} dBm"
if iw dev "$IFACE" set txpower fixed 3300 2>/dev/null; then
    echo "    已尝试固定 33dBm（驱动可能自行封顶）"
else
    echo "    驱动不支持固定 txpower，保持自动（当前已接近上限，够用）"
fi
iw dev "$IFACE" info | awk '/channel|txpower/ {print "    " $0}'

echo
echo "==> 验证"
iw dev "$IFACE" get power_save
echo "    全局配置：$(grep -h 'wifi\.powersave' /etc/NetworkManager/conf.d/*.conf 2>/dev/null | tr '\n' ' ')"
echo "完成：$IFACE 的 WiFi 省电已永久关闭（重启/重连/换网络都保持）。"
