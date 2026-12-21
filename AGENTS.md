# 工作范围

- GongChuang_NewCar 是唯一持续维护的新车项目。相邻 GongChuang 为旧车，只作只读参考；除非用户明确要求，不修改旧车。
- 默认主固件是 UniversalCar（STM32F407），不是 Universalcar_103。Turntable 系列为配套/历史工程，不随主固件机械同步。
- 当前硬件：6 个 ZDT + 1 个达妙 yaw，共用 CAN1 1 Mbps；OPS 占 UART4 921600；树莓派走 USART6 有线 PiComm；IMU 使用 USART3 MSPM0+XV7011。
- 保留工作区已有未提交改动。硬件宏以 RobotConfig.h 为入口；涉及生成外设配置时同步 UniversalCar.ioc 和实际初始化代码。
- 硬件、坐标系、协议或启动方式改变后，同步 README、docs 和 raspberrypi/docs。厂商手册不随项目改写。
- 核查和实车待验证项见 docs/新车移植核查.md。静态检查/编译通过不能表述为实车测试通过，不自动烧录或启动动力。
