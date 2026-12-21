#!/usr/bin/env bash
# PC（Ubuntu / 带桌面的 Linux）上位机一次性准备。
#
# 树莓派那边跑 scripts/setup.sh 装的是整车环境（串口、蓝牙、I2C、YDLIDAR）；
# PC 上只跑 motion_gui.py，唯一需要的 ROS 包是 car_interfaces，所以这里只做：
#   1) 装 Python 依赖（tkinter / pyserial / colcon）
#   2) 清掉从树莓派拷来的 car_interfaces 构建产物（架构不同，必须重编）
#   3) 用本机 ROS 重新构建 car_interfaces
#   4) 自检 import
#
# 用法：
#   bash scripts/setup_gui_pc.sh
#   ROS_DISTRO=jazzy bash scripts/setup_gui_pc.sh     # 手动指定发行版
#
# 不用 set -u：ROS2 的 setup.bash 会引用未定义的 AMENT_TRACE_SETUP_FILES。
set -eo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$REPO_ROOT/ros2_ws"

# ---------------- 1. 找 ROS2 ----------------
if [ -z "${ROS_DISTRO:-}" ]; then
    if [ -f /opt/ros/lyrical/setup.bash ]; then
        ROS_DISTRO=lyrical
    else
        ROS_DISTRO="$(ls /opt/ros 2>/dev/null | head -n1 || true)"
    fi
fi
if [ -z "${ROS_DISTRO:-}" ] || [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    echo "[!] 没找到 ROS2。先按官方文档安装桌面版，再回来跑本脚本。" >&2
    echo "    装好后也可以指定：ROS_DISTRO=jazzy bash $0" >&2
    exit 1
fi
echo "==> ROS2：${ROS_DISTRO}（/opt/ros/${ROS_DISTRO}）"

# 两边必须以同一个 ROS_DOMAIN_ID 组网（默认 0，和树莓派一致）。
echo "==> ROS_DOMAIN_ID：${ROS_DOMAIN_ID:-0}（要和树莓派一致）"

# ---------------- 2. Python / 系统依赖 ----------------
echo "==> 安装 python3-tk / python3-serial / colcon"
sudo apt-get update
sudo apt-get install -y \
    python3-tk python3-serial python3-colcon-common-extensions

# ---------------- 3. 清掉旧构建产物 ----------------
# 从树莓派整目录拷过来时，build/install 是 aarch64 的，PC 上 import 必失败。
if [ -d "$WS/build/car_interfaces" ] || [ -d "$WS/install/car_interfaces" ]; then
    echo "==> 清理旧的 car_interfaces 构建产物（跨机器拷贝后必须重编）"
    rm -rf "$WS/build/car_interfaces" "$WS/install/car_interfaces"
fi

# ---------------- 4. 构建 + 自检 ----------------
source "/opt/ros/${ROS_DISTRO}/setup.bash"
echo "==> 构建 car_interfaces"
( cd "$WS" && colcon build --packages-select car_interfaces --symlink-install )

source "$WS/install/setup.bash"
python3 -c 'import car_interfaces; print("==> car_interfaces OK")'

cat <<EOF

完成。接下来：
  1) 树莓派：bash scripts/run_car.sh <PC的IP>      # 告诉 Pi 去哪里找上位机
  2) 本机  ：bash scripts/run_gui.sh <树莓派的IP>   # 告诉上位机去哪里找 Pi
     （两台机器在同一 WiFi；都默认 ROS_DOMAIN_ID=0）
  3) 防火墙放行 DDS：sudo ufw allow 7400:7500/udp
  4) 雷达：D6 插在这台 PC 上才能真扫；否则在界面里勾【模拟雷达】。
EOF
