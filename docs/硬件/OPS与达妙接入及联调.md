# OPS 与达妙 yaw 接入及联调

依据新车当前代码整理，2026-12-09。以下参数是软件配置，电机型号、固件映射范围和接线仍需与实物核对。

## 连接和参数

| 设备 | 当前配置 | 对应代码 |
|---|---|---|
| OPS Odom1_lite | TX→PC11，RX→PC10，独立 5V、共地；UART4 921600 8N1 | Ops.c / OPS_* |
| 达妙 yaw | MIT 标准帧，控制 ID 1，Master ID 0，1 Mbps | DMMotor.c / DM_YAW_* |
| ZDT | 扩展帧地址 1–4、6、7，1 Mbps | ZdtMotor.c |
| IMU | MSPM0+XV7011 TX→PB11，RX→PB10，115200 | IMU_USE_MSPM0=1 |
| 树莓派 | GPIO14 TX→PC7，GPIO15 RX←PC6，共地，115200 | USART6 / PiComm |

标准帧与扩展帧 ID 空间不同，但仍共用物理总线和带宽，所有节点必须使用相同速率。当前 can.c 为 42 MHz / 3 / (1+11+2) = 1 Mbps，总线两端各 120Ω。达妙使用 Kp=0、Kd=0.8、零前馈力矩作速度源；默认加速度 3000°/s²，方向由 DM_YAW_CMD_SIGN 决定。MIT 的位置/速度/力矩映射必须与电机实际固件一致，不凭型号名称推断。

## OPS 启动和回退

1. 上电静止至少 4 秒。收到遥测且等待 3 秒后，固件依次发送周期 10 ms、POS_CLEAR、轮径 48 mm，间隔 100 ms。
2. 配置流程完成且 IMU 有新鲜反馈后锁存航向偏移，把 OPS x/y 旋转到 IMU 世界系。CfgDone 只表示命令发送完成，未实现 ACK 匹配重试；查看 AckCount / LastAckStatus，确认实物接受配置。
3. PosValid=1 时位置由 OPS 提供，yaw 仍用 IMU。超时 300 ms 自动回退编码器积分；轮速/实际车速不因 OPS 在线而停止计算。
4. OPS 恢复时重新采用绝对位置，可能修正回退误差。不要在行驶中独立重启 OPS 或发送清零；这会改变绝对坐标基准。停机重启整套系统后重新标定。
5. `/set_odom` 只改变桥接节点坐标变换，继续供视觉和导航使用，不修改 OPS 内部零点。

## OPS 安装偏心（原地自转）

OPS 输出的是 **OPS 模块自身**的全局位置。若模块不在车体旋转中心，原地自转时 OPS 的 X/Y 会绕旋转中心画圆；底盘位置环需要的是旋转中心。`Ops_GetPosition` 在航向对齐之后，用当前 `Imu.Yaw` 把随车旋转的安装偏置反算掉：

    车体旋转中心 = OPS世界位置 - R(Imu.Yaw) · (OPS_MOUNT_X_MM, OPS_MOUNT_Y_MM)

- `OPS_MOUNT_X_MM`：OPS 相对车体旋转中心的车体 X（+X 车头，mm）；`OPS_MOUNT_Y_MM`：车体 Y（+Y 车左，mm）；默认 `0/0` 表示 OPS 就在旋转中心。
- 先按 `OPS_SWAP_XY` / `OPS_X_SIGN` / `OPS_Y_SIGN` 调好方向、轮径，再标偏心。
- 标定：车放平、OPS 在线、IMU 有新鲜反馈；原地缓慢自转 360°（不要移动车体中心），记录 OPS 原始 X/Y 轨迹，轨迹圆心就是车体旋转中心。把圆心到某帧 OPS 位置的向量按该帧车头方向投到车体系，得到 `(dx, dy)`；偏置半径 = `sqrt(dx²+dy²)`。填入 `RobotConfig.h` 的 `OPS_MOUNT_X_MM` / `OPS_MOUNT_Y_MM`，重新编译烧录。
- 验收：原地自转 360° 后 `Chassis.Pos.X/Y` 应基本不画圆；OPS 原始 X/Y 轨迹圆心等于车体旋转中心。偏置随车头旋转，不能用固定方向平移补偿。

## 新车标定顺序

- 先低速架空验证四轮方向、达妙正速度对应反馈方向。达妙限位方向用 DM_YAW_CMD_SIGN，旧 ZDT yaw 的 GIMBAL_YAW_CMD_SIGN 不生效。
- 停机备份并重新示教 `~/.ros/gimbal_limits.json`；复核 `上位机/tune_profile.json`、servo_profile.json 及任务 JSON 的 yaw 角度。旧车缓存会覆盖默认限位。
- 固定软件零点，分别验证三轴最小/最大限位、回程、松轴、退出松轴、失能和重新使能。yaw 触及软限位时下发速度立即清零；这不保证电机在机械上零制动距离，应留余量。
- 直行/横移各测 1 m，原地转 90°，核对 OPS_SWAP_XY、OPS_X_SIGN/Y_SIGN/YAW_SIGN、轮径与 IMU 方向。方向宏作用顺序以 Ops_GetPosition 为准。
- OPS 安装偏心：方向/轮径确认后，原地自转 360° 标定 `OPS_MOUNT_X_MM/Y_MM`；自转时 `Chassis.Pos` 不应绕圆。
- 相机安装、yaw 机构、底盘尺寸有变化时，重新标定视觉参考中心、仿射矩阵、像素比例和抓放角度，再单步跑 color_pick / calibrate / vision_put，最后全图。

## 验收记录（待实车执行）

| 项目 | 判据 |
|---|---|
| 执行轴在线 | motor_mask=0x7F；该掩码不包含 OPS |
| OPS 启动 | FrameCount 持续增加，CfgDone=1、PosValid=1；CRC 错误率可接受且 ACK 无失败 |
| OPS 偏心 | 原地自转 360°：OPS 原始 X/Y 轨迹圆心=车体旋转中心；`Chassis.Pos.X/Y` 不绕圆 |
| 里程计 | OPS 在线时轮速/车速随实际运动变化；无运动时归零 |
| 回退与恢复 | 停车断开 OPS 信号超过 300 ms，编码器接管；恢复后核对坐标修正，再低速验证 |
| 通信保护 | 心跳中断超过 500 ms 自主失能，恢复后需重新使能 |
| 云台 | 置零/限位/松轴与位置、速度目标切换正确；重使能无旧目标残留 |
| 业务 | move/turn/goto、color_pick、calibrate、vision_put、组合任务逐项通过 |

只完成源码检查和离线验证不能勾选这些实车项。
