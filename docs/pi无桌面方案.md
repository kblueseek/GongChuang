可以完全不用 Pi 的桌面。你现在的工程其实已经为无头运行做过准备了：`vision_node` 会检查有没有 `DISPLAY`，没有就自动把 `headless=true`，不再开 `cv2` 预览窗口（见 [node.py:96-101](../raspberrypi/ros2_ws/src/vision_node/vision_node/node.py#L96-L101)）。唯一缺的就是“调试时看画面”这一环。

## 一、无桌面开发 + 跑车的完整链路

**代码**：VSCode Remote-SSH 直接改 Pi 上的代码，用集成终端跑 `colcon build`、`git`，完全不需要桌面。

**跑车**（两个终端）：

```bash
# Pi（SSH 进去，用 tmux 挂着，断开也不停）
ssh kbluepi-ts
tmux new -s car
bash ~/GongChuang_NewCar/raspberrypi/scripts/run_car.sh 100.81.18.28   # 参数是 PC 的 tailscale IP

# PC（另开终端；或者在 VSCode 本地窗口里跑）
cd ~/GongChuang_NewCar/raspberrypi
bash scripts/run_gui.sh 100.68.112.44                            # 参数是 Pi 的 tailscale IP
```

**关掉桌面省内存**（可选但推荐，Pi 现在只剩 800M 左右）：

```bash
sudo systemctl set-default multi-user.target   # 以后开机不进桌面
sudo reboot
# 想临时进桌面：sudo systemctl set-default graphical.target && sudo reboot
```

关掉 GNOME 大约能省 600~800MB。`status_display` 的 I2C 小屏、串口、雷达都不依赖桌面。

建议再做个 systemd 服务让 `run_car.sh` 开机自启，或者至少用 tmux，这样 SSH 断了车也不会停。

## 二、看视觉画面：不是只能远程桌面

先讲一个关键约束：**摄像头只能有一个主人**，`vision_node` 独占 `/dev/video0`（README 里专门写了这点）。所以不能另起一个 MJPEG 推流进程去抓摄像头——**流必须从 `vision_node` 内部发出来**。

按推荐程度：

| 方案 | 是什么 | 优点 | 缺点 |
|---|---|---|---|
| **① MJPEG over HTTP** | vision_node 里开个小 HTTP 服务，浏览器打开 `http://100.68.112.44:8081` | 零客户端安装，手机也能看；延迟低；以后能嵌进上位机 | 要加约 60 行代码 |
| **② ROS2 `CompressedImage`** | 发 `/vision/image/compressed`，PC 上 `rqt_image_view` 看 | 和现有 ROS 调试打通，可配 Foxglove | PC 要装 `rqt_image_view`，要多开一个窗口 |
| **③ Foxglove Studio** | 基于 ②，桌面端看图像+曲线 | 调试信息最全 | 多装一个软件 |
| **④ VNC / RDP 远程桌面** | 看整个 Pi 桌面 | 什么都能操作（标定工具、文件管理器） | 最重：GNOME+编码，Pi 内存紧张；**无头后需要保留自动登录会话才能用** |
| **⑤ `ssh -X` + cv2.imshow** | X 转发窗口 | 不用改代码 | 视频延迟大、体验差，不推荐 |

**推荐组合：无头 + ① 或 ②。**

两个关键设计点：

1. **推“调试图”而不是原始画面**。你现在 `calibrate` / `color_pick` 在非 headless 时会画检测框、环数、稳定帧进度（[calibrate.py:249-265](../raspberrypi/ros2_ws/src/vision_node/vision_node/businesses/calibrate.py#L249-L265)）。推流应该把这些已经画好的帧推出去，否则你只能看到原始摄像头，调阈值时没有意义。
2. **必须用 JPEG 压缩、降频降分辨率**。原始 `Image` 话题 1280×720×3 在 10fps 下约 27MB/s，tailscale/WiFi 扛不住；JPEG 质量 60、缩到 640×360、10fps，大约 0.3~0.6MB/s，很轻松。

如果你想要“在浏览器里点开就能看”，选 ①；如果想把视觉画面也接进现有的 ROS 调试体系（比如和 `/odom`、`/vision/status` 一起看），选 ②。

## 三、我的建议

- 平时开发：VSCode Remote-SSH，无桌面；
- 跑车：Pi 上 tmux 跑 `run_car.sh`，PC 跑上位机；
- 看画面：在 `vision_node` 里加一个 **推流钩子**（参数控制 `stream_hz` / 端口），把业务画好的调试图用 JPEG 推出来。MJPEG 和 ROS 话题可以共用同一段编码逻辑，两个都加上也不复杂。

要我直接实现吗？我倾向先做 **MJPEG + 浏览器**（最省事），同时顺手发一个 `CompressedImage` 话题，这样两种看法都支持。实现大概涉及：

- `business.py`：给 `BusinessContext` 加一个 `preview(frame)`；
- `node.py`：限频、缩图、JPEG 编码、HTTP 服务（或 publisher）；
- `calibrate.py` / `color_pick.py` / `vision_put.py`：把现在只在 `not headless` 时画的那一帧改成“总是画好交给 preview”；
- `vehicle.yaml`：加 `stream_hz`、`stream_port`、`stream_quality` 参数。

你说一声我就按这个方案改，并先在有桌面的 Pi 上验证一遍再切无头。