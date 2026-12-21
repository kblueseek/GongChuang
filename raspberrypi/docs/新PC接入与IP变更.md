# 新 PC 接入与 IP 变更操作

> 新车基线：维护目录 GongChuang_NewCar；OPS 提供位置、IMU 提供航向，yaw 为达妙。换车标定与验收见仓库 `docs/硬件/OPS与达妙接入及联调.md`。Linux 检出路径以实际目录为准。

> 适用：把上位机（`motion_gui.py`）搬到另一台 Ubuntu 电脑上跑，车上的 ROS 节点仍留在树莓派。
> 相关脚本：[setup_gui_pc.sh](../scripts/setup_gui_pc.sh)、[run_gui.sh](../scripts/run_gui.sh)、
> [run_car.sh](../scripts/run_car.sh)、[_dds_peer.sh](../scripts/_dds_peer.sh)
> 完整界面说明见 [上位机使用说明.md](上位机使用说明.md)。

---

## 1. 先分清三块东西跑在哪

| 东西 | 跑在哪 | 说明 |
|---|---|---|
| `f407_bridge` / `motion_planner` / `vision_node` / 手柄 | **树莓派** | `run_car.sh` 拉起 |
| 上位机 `motion_gui.py`（动作序列 + 雷达地图） | **新 PC** | `run_gui.sh` 拉起 |
| 浏览器看视觉画面 | **任意能访问 Pi 的电脑/手机** | Pi 上 `vision_node` 自带 HTTP 推流，端口 8081 |

关键点：**画面不是 PC 提供的**，是树莓派直接推给浏览器的。新 PC 上不装任何东西、不编译，也能看画面；同理，只跑 GUI 不看画面也完全正常。

---

## 2. 新 PC 一次性准备

### 2.1 系统要求

- Ubuntu / 带桌面的 Linux（Windows 只能跑 `上位机/windows_preview/` 的离线预览，不连车）。
- 装好 ROS 2 桌面版（版本跟着 Ubuntu 走：24.04→Jazzy，22.04→Humble）。
  **能装和树莓派相同的 Lyrical 最稳**，不同版本标准消息通常能通，但自定义消息有类型哈希不一致的风险。
- 能访问树莓派的 IP（同一 WiFi / 同网段，或两边都装 Tailscale）。

### 2.2 拷贝工程

**直接拷整个 `raspberrypi/` 目录，不要只 `git clone`。**
浏览器推流（`vision_node/video_stream.py`）和 PC 准备脚本（`setup_gui_pc.sh`）目前还没提交到 git，clone 会丢；`nodes.json` / `field.json` 等也有未提交改动。

```bash
# 在旧机器或共享盘上执行，%NEWPC% 换成新电脑
rsync -av --exclude 'ros2_ws/build' --exclude 'ros2_ws/install' \
          --exclude 'ros2_ws/log' --exclude '__pycache__' \
          raspberrypi/ %NEWPC%:~/
```

拷到哪都行，脚本内部用相对路径，不依赖固定家目录。

### 2.3 装依赖并编译

```bash
cd ~/raspberrypi
bash scripts/setup_gui_pc.sh
```

它做四件事：

1. 装 `python3-tk`、`python3-serial`、`colcon`；
2. 清掉从树莓派拷来的 `car_interfaces` 构建产物（架构不同，不能直接用）；
3. 用本机 ROS 重新编译 `car_interfaces`；
4. `import car_interfaces` 自检。

> 只需编译 `car_interfaces` 这一个纯接口包，**不用编译整车工作区**。
> 如果脚本提示找不到 ROS，先装 ROS 2 桌面版；想指定版本：
> `ROS_DISTRO=jazzy bash scripts/setup_gui_pc.sh`。

### 2.4 网络准备

- 两台机器 `ROS_DOMAIN_ID` 必须一致，默认都是 `0`。
- 树莓派设置单播（见第 3 节），两边都会生成 `~/.ros/fastdds_unicast_peer.xml`。
- 防火墙放行（`sudo ufw status` 不是 inactive 才需要）：
  ```bash
  # 两边都放行 DDS
  sudo ufw allow 7400:7500/udp
  # 树莓派上额外放行浏览器推流
  sudo ufw allow 8081/tcp
  ```

---

## 3. 每次运行的启动顺序

### 3.1 树莓派：告诉它 PC 在哪

```bash
ssh kbluepi
cd ~/GongChuang_NewCar/raspberrypi
bash scripts/run_car.sh <PC的IP>
```

看到 `[i] 已启用单播发现，对端 = <PC的IP>` 就对了。
同机跑 GUI 或组播本来能通时，可以不传 IP。

### 3.2 PC：告诉上位机树莓派在哪

```bash
cd ~/raspberrypi
bash scripts/run_gui.sh <树莓派的IP>
```

- 必须在**桌面/VNC 里**跑，不能只 SSH（`no display`）；也可以 `ssh -X`。
- 脚本会打印 `ROS_DOMAIN_ID` 和 6 秒内发现的节点；没有节点会给出排查提示。
- 首次运行若提示 "car_interfaces 不可用 …… 重新构建"，是跨机器拷贝的正常现象，等它编完即可。

### 3.3 浏览器看画面

任意能访问树莓派的设备打开：

```
http://<树莓派的IP>:8081/
```

- 只在 `run_car.sh`（含 `vision_node`）运行时才有画面；摄像头被 `vision_node` 独占。
- 关掉标签页推流立刻停止，不占 CPU；端口可在
  [vehicle.yaml](../ros2_ws/src/car_bringup/config/vehicle.yaml) 的 `stream_port` 改，设 `0` 关闭。
- 辅助接口：`/status.json`（客户端数、帧率、最新帧时间）、`/snapshot.jpg`（单帧截图）。

### 3.4 验证连通

```bash
# PC 上
ros2 node list        # 应能看到 /f407_bridge /motion_planner /vision_node ...
ros2 topic list | grep odom
```

---

## 4. IP 变了怎么办

**结论：没有任何配置文件需要改。IP 只作为启动参数使用，每次启动现传。**

`run_gui.sh` / `run_car.sh` 每次运行都会用传入的 IP 重新生成
`~/.ros/fastdds_unicast_peer.xml`，不会残留旧地址。

### 4.1 先查新 IP

```bash
# 在被查的那台机器上
hostname -I
# 或
ip -4 addr show | grep 'inet '
```

树莓派如果用 Tailscale，也可以用固定地址：`tailscale ip -4`（例如 `100.x.x.x`）。

### 4.2 改动清单

| 变化的地址 | 要改的地方 | 具体操作 |
|---|---|---|
| **PC 的 IP 变了** | 树莓派启动参数 | 重启 `run_car.sh <新PC的IP>` |
| | PC 自身 | 不用改 |
| **Pi 的 IP 变了** | PC 启动参数 | 重启 `run_gui.sh <新Pi的IP>` |
| | 浏览器地址 | 改成 `http://<新Pi的IP>:8081/` |
| **两边都变了** | 两边启动参数 + 浏览器 | 按上面两行分别处理 |
| `ROS_DOMAIN_ID` 变了 | 两边环境变量 | `export ROS_DOMAIN_ID=<同一个值>` 后再启动 |

注意：

- 改了 IP 必须**重启对应脚本**，运行中改环境变量不会生效。
- 只改一边、另一边还传旧 IP，会出现 "一个节点都发现不了"。
- 传错 IP 时脚本不会报错，只会打印 `[i] 已启用单播发现，对端 = xxx`，先核对这行。
- 如果忘了传 IP 且组播也不通，现象同样是一个节点都没有。

### 4.3 建议：把 IP 固定下来

每次改 IP 很烦，二选一：

1. **路由器里做 DHCP 地址保留**，让 PC / 树莓派每次拿到同一地址；
2. **两边都装 Tailscale**，用 `tailscale ip -4` 得到的固定地址互连（不要求同一 WiFi）。

固定后再按第 3 节的命令启动即可，换网络也不用改。

---

## 5. 常见问题

| 现象 | 排查 |
|---|---|
| PC 上 `ros2 node list` 为空 | ① `run_car.sh` 起了吗；② 两边 `ROS_DOMAIN_ID` 一致吗；③ 启动参数里的 IP 对不对；④ 防火墙 `7400:7500/udp` |
| 浏览器 8081 打不开 | ① `run_car.sh` 在跑吗（`vision_node` 才有推流）；② Pi 上 `ss -ltnp \| grep 8081`；③ 防火墙 `8081/tcp`；④ 换 `http://<Pi IP>:8081/status.json` 看服务是否响应 |
| 画面能开但一直不动 | 摄像头被别的进程占用，或 `vision_node` 没启动业务；看 Pi 终端日志 |
| GUI 报 `no display` / `Authorization required` | 在桌面/VNC 里跑，或 `ssh -X`；不要只 SSH |
| 提示 `car_interfaces 不可用` | 正常，等它自动重编；编不过看 `colcon` 报错和 ROS 版本 |
| 雷达连不上 | D6 必须插在**跑 GUI 的这台 PC** 上；串口名可能不是 `/dev/ttyUSB0`，界面里改；没雷达就勾【模拟雷达】 |
| 遥测延迟抖 100~300ms | 树莓派 WiFi 省电，`sudo bash scripts/tune_wifi.sh` |

---

## 6. 一页速查

```bash
# —— 新 PC 首次 ——
rsync -av --exclude 'ros2_ws/build' --exclude 'ros2_ws/install' \
          --exclude 'ros2_ws/log' --exclude '__pycache__' raspberrypi/ <新PC>:~/
cd ~/raspberrypi && bash scripts/setup_gui_pc.sh

# —— 每次 ——
# 树莓派
bash scripts/run_car.sh <PC的IP>
# PC
bash scripts/run_gui.sh <Pi的IP>
# 浏览器
http://<Pi的IP>:8081/

# —— IP 变了 ——
hostname -I                       # 查新 IP
# 然后按新 IP 重启上面两条 run_*.sh；浏览器 URL 跟着换 Pi 的 IP
```
