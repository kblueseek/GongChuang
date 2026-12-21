# 新车 F407 CubeMX 配置与重新生成

本指南对应 UniversalCar/UniversalCar.ioc（STM32F407VET6），不适用于 Universalcar_103。

## 当前外设基线

| 资源 | 引脚/参数 | 用途 |
|---|---|---|
| 时钟 | HSE 8 MHz，HCLK 168 MHz，APB1 42 MHz，APB2 84 MHz | 与当前 main.c 一致 |
| CAN1 | PB8 RX / PB9 TX；PSC=3，BS1=11TQ，BS2=2TQ，SJW=1TQ | 1 Mbps；6 个 ZDT 扩展帧 + 达妙 yaw 标准帧 |
| USART1 | PA9 TX / PA10 RX，115200；DMA2 Stream7 TX | 调试 |
| USART2 | PA2 TX / PA3 RX，115200 | 默认停用的 BLE 接口 |
| USART3 | PB10 TX / PB11 RX，115200 | 当前 MSPM0+XV7011，保留 JY901S 兼容 |
| USART6 | PC6 TX / PC7 RX，115200 | PiComm 有线主链路 |
| UART4 | PC10 TX / PC11 RX，921600，8 倍过采样 | OPS 专用 |
| UART5 | PC12 TX / PD2 RX，115200 | 历史电机串口，当前不用 |
| TIM3 CH1/2/3 | PA6 / PA7 / PB0；PSC=83，ARR=19999 | 50 Hz 三路舵机 |
| TIM2 CH1 | PA5 | 补光灯 PWM |
| FreeRTOS | CMSIS-RTOS v1，TIM7 HAL 时基 | 五任务，见 freertos.c |

CAN 开启 AutoBusOff，关闭 AutoRetransmission；接收过滤器需同时接收标准/扩展帧，不能改成只收 ZDT 扩展帧。

## OPS DMA 的归属

UART4_RX 的 DMA1 Stream2 Channel4 **由 Ops.c 在运行时建立**，循环、字节宽度、高优先级；IDLE 中断从 UART4_IRQHandler 调 Ops_IRQHandler。DMA1_Stream2_IRQHandler 也由 Ops.c 定义。当前 .ioc 记录 UART4 波特率/过采样，不另外生成此 DMA 句柄/中断，以免与手写实现重复。

USART3 和 UART4 的波特率、CAN1 位时序已同步到 .ioc。Ops_Init 仍会再次应用 OPS 串口参数并配置 DMA，不要删去初始化调用。

## 重新生成后必须核对

1. 使用当前 .ioc 生成 MDK-ARM 工程，保留 USER CODE。先保留 Git 差异，避免覆盖已有业务修改。
2. 核对 can.c 的 1 Mbps 位时序，以及 CAN 回调按 IDE 分流到 DMMotor_RxCallback / ZdtCan_RxCallback；远程帧不参与反馈解析。
3. 核对 UART4_IRQHandler 在 HAL 处理前调用 Ops_IRQHandler，串口错误回调仍调用 Ops_ErrorCallback；不要重复生成 DMA1_Stream2_IRQHandler。
4. 核对 USART3/6 的字节接收重挂、USART1 DMA 和 PiComm 回调。不要用旧指南中的简化回调覆盖当前实现。
5. Keil 工程必须包含 Ops.c、DMMotor.c、MSPM0imu.c 和原有 Task / ExHardware / UserLibrary。header.h 保留对应头文件。
6. freertos.c 中主任务仍链接到 Task/ 实现；不得只运行生成的 weak 空任务。任务周期在各 Task.c 中定义。
7. 重新编译，并按 [接入及联调](硬件/OPS与达妙接入及联调.md) 逐项验证后手动烧录。

主机上的历史构建日志不能代表新生成配置已通过测试。厂商库、C8T6 配置指南和旧无线链路资料保留作参考，不能直接替换本表。
