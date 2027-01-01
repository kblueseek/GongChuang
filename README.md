# 物流搬运智能车 — 新车电控工程

本目录 `GongChuang_NewCar` 是后续唯一维护入口（当前 Git 分支 `newcar`）。旧车 `GongChuang` 仅作历史参考。固件、树莓派、视觉、上位机和文档的后续改动都在本目录进行。

## 新车硬件

- 主控：STM32F407VET6 + FreeRTOS；树莓派运行 ROS2、任务规划与视觉，上位机可在 PC 运行。
- 底盘：4 × ZDT（地址 1–4）；升降/伸缩：2 × ZDT（地址 6/7）。ZDT 使用 CAN1 扩展帧。
- 云台 yaw：达妙 DM4310，CAN1 标准帧 MIT 模式，控制 ID=1、反馈 Master ID=0。与 ZDT 共用 **1 Mbps** 总线；当前不注册 ZDT 地址 5。
- 里程计：OPS Odom1_lite，UART4 PC10/PC11，921600 8N1，DMA 循环接收。初始化并与 IMU 对齐后提供 x/y；不可用时回退四轮编码器积分。轮速/实际车速始终由编码器计算。
- OPS 安装偏心：`OPS_MOUNT_X_MM` / `OPS_MOUNT_Y_MM`（车体系，+X 车头、+Y 车左）默认 0/0；`Ops_GetPosition` 按当前 `Imu.Yaw` 把随车旋转的偏置反算掉，车原地自转时底盘位置得到的是旋转中心。标定见 [OPS与达妙接入及联调](docs/硬件/OPS与达妙接入及联调.md)。
- 航向：当前 `IMU_USE_MSPM0=1`，MSPM0G3507 + XV7011 接 USART3 PB10/PB11，115200；保留 JY901S 宏切换兼容。
- 树莓派：USART6 PC6/PC7，115200，有线双向 PiComm。BLE 上行、LoRa 下行均关闭；UART4 已归 OPS，不得接 LoRa。
- 夹爪/载物盘/相机：TIM3 三路舵机；补光灯：TIM2_CH1 PA5。

## 保留的业务逻辑

底盘运动学、航向/位置闭环、动作序列、手柄、视觉抓放/对准、在线调参、云台软件零点/限位/松轴和超时失能均已保留。ROS2 话题及 PiComm 协议兼容旧车，在线掩码 bit4 仍代表 yaw，达妙替换不改变上层轴编号。

换硬件后的安装方向、云台限位、相机几何和动作角度需要重新实测；旧 JSON 是移植基线，不能当成新车标定结果。

## 开发入口

| 内容 | 路径 |
|---|---|
| 当前主控固件 | `UniversalCar/MDK-ARM/UniversalCar.uvprojx` |
| 硬件与控制宏 | `UniversalCar/Core/Inc/RobotConfig.h` |
| ROS2 启动/配置 | `raspberrypi/ros2_ws/src/car_bringup/` |
| 任务与视觉 | `raspberrypi/ros2_ws/src/motion_planner/`、`vision_node/`、`raspberrypi/vision/` |
| PC/树莓派上位机 | `raspberrypi/上位机/` |
| 历史或配套控制器 | `Universalcar_103/`、`Turntable/`、`Turntable_103/`；不是当前新车 F407 主固件 |

Keil 编译上述 `UniversalCar.uvprojx`，检查零错误后手动烧录。树莓派在新车检出目录执行：

```bash
cd ~/GongChuang_NewCar/raspberrypi/ros2_ws
colcon build --symlink-install
cd ..
bash scripts/run_car.sh           # PC 远程上位机时在后面加 PC 的 IP
```

Linux 检出目录可自定，命令以实际路径为准。上电保持整车静止至少 4 秒，并确认 `Ops.CfgDone=1`、`Ops.PosValid=1` 后再标定/运行。配置流程目前只确认命令发送成功，仍需核对 ACK 和实测位置。

## 文档

| 文档 | 说明 |
|---|---|
| [新车移植核查](docs/新车移植核查.md) | 对照范围、修复、剩余实车验证项 |
| [工程结构与模块说明](docs/工程结构与模块说明.md) | 任务、数据流、通信与维护入口 |
| [OPS与达妙接入及联调](docs/硬件/OPS与达妙接入及联调.md) | 新增硬件配置、故障定位、验收步骤 |
| [引脚分配表](docs/硬件/引脚分配表.md) | 新车接线 |
| [CubeMX配置指南](docs/CubeMX配置指南.md) | 主固件生成与手写代码保留 |
| [当前视觉调用结构](docs/当前视觉调用结构.md) | 视觉维护与换车标定入口 |
| [项目方案](docs/项目方案/项目方案.md) | 系统方案，同目录 Word 版本同步维护 |
| [树莓派说明](raspberrypi/README.md) | 启动、ROS2 和上位机指南 |
| [24V电源板设计](docs/硬件/24V电源板设计.md) | 原电源设计参考，达妙支路需按实物复核 |
| [ZDT Y42 手册](docs/zdt电机/ZDT%20Y42第二代闭环步进电机使用说明V1.1.md) | 厂商参考 |
| [ZDT X42S 手册](docs/zdt电机/ZDT_X42S第二代闭环步进电机用户手册V1.0.5_260527.md) | 厂商参考 |

### 第三版整车云台限位规划

用 Edge 或 Chrome 打开 [离线三轴模型](tools/gimbal/index.html)，采用装配体 3B 的默认配置和两级碰撞检测，包含前置物料盘、电路板和独立后悬挂。转盘默认固定在 CAD 角度，可选整圈检测。可切换空爪和夹持 2027 物料，标定电机角与位移、修改碰撞包围盒并导出固件参数。[操作与检查说明](docs/云台限位规划.md) 列出了实车待测项。更新限位后需重新导出含细分盒的 GimbalGeometry.h。附带几何和比例未经实车确认，F407 空间检查默认关闭。
