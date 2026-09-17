# 下一版双轴 Hall + AB 引脚复核

日期：2026-09-14。范围：用户提供的 STM32F405RGT6/LQFP64 MCU 截图、当前工作区源码、ST DS8626/RM0090。用户明确：现有 M0/M1_ENC_A/B/Z 是每轴三根霍尔线，Z 网络不是编码器 index。

2026-09-16 更新：本文件保留初步候选 A。结合封装分区和扩展资源后，优先候选 B 改为 M0 Hall=PC4/PB12/PC9、M1 Hall=PC13/PC14/PC15；资源、接口和布线条件详见 [后续完整复核](hall_ab_next_revision_layout_review.md)。仍需实际 PCB 几何才能定稿整板最优走线。

本次仅静态复核并记录结果；未改固件、原理图或 PCB，未读取运行板配置、编译、烧录或实测。工作区已存在的修改和评估文件不是本次实施的结果。

## 结论与范围

允许下一版调整四根霍尔信号的 MCU 走线时，可保留图示现有功能并增加两组硬件 AB 输入，无需更换 MCU。若所有原有 MCU 信号接线固定，只使用截图 NC 引脚，则无法得到两组原生定时器正交编码器输入。

“现有功能”指截图已连接的双功率级、采样、UART、CAN、USB、SPI/片选、SWD、AUX 等功能。不能据此声称被占用 NC 引脚的可选 ADC、USART2、通用 PWM、通用 GPIO 等用途仍可同时使用。

## 建议分配

Hall U/V/W 在这里分别指原 ENC_A/B/Z 三根逻辑信号；不推断电机实际插座针序。

| 功能 | 当前 MCU 引脚 | 下一版 MCU 引脚 | LQFP64 脚号 | 方式 |
|---|---|---|---|---|
| M0 Hall U | PB4 | PA2 | 16 | 数字输入 |
| M0 Hall V | PB5 | PA3 | 17 | 数字输入 |
| M0 Hall W | PC9 | PC9 | 40 | 数字输入，保持 |
| M1 Hall U | PB6 | PC4 | 24 | 数字输入 |
| M1 Hall V | PB7 | PB12 | 33 | 数字输入 |
| M1 Hall W | PC15 | PC15 | 4 | 数字输入，保持 |
| 新增 M0 AB-A | 无 | PB4 | 56 | AF2/TIM3_CH1 |
| 新增 M0 AB-B | 无 | PB5 | 57 | AF2/TIM3_CH2 |
| 新增 M1 AB-A | 无 | PB6 | 58 | AF2/TIM4_CH1 |
| 新增 M1 AB-B | 无 | PB7 | 59 | AF2/TIM4_CH2 |

截图 NC 为 PA2、PA3、PB2、PB12、PC4、PC13、PC14、PD2，共八根。此方案使用四根，剩 PB2、PC13、PC14、PD2。PB2 兼作 BOOT1，此方案不使用。无需新增使用 PC13/PC14。

两组原霍尔连接器可保留外部针序，但板内四根走线需变更；新增 AB 是独立网络，不能与对应旧霍尔输出短接。

## 霍尔是否依赖 TIM 编码器模式

1. `Firmware/Board/v3/Src/tim.c:218`、`:251` 确实将 TIM3/TIM4 初始化为 TI12 编码器模式；`Firmware/MotorControl/encoder.cpp:51` 通用 setup 会调用 `HAL_TIM_Encoder_Start()`。
2. 但 `encoder.cpp:682` 中，MODE_HALL 不取 CNT，MODE_INCREMENTAL 和原型 MODE_HALL_AB 才读取 CNT。
3. `encoder.cpp:715` 读取各端口 IDR；`:730` 组合三位 Hall 状态；`:908` 的 MODE_HALL 根据状态变化计算位置。`encoder.hpp:136` 的采样端口为 GPIOA/B/C，新分配全部在其中。
4. 普通构建的默认 ENC 引脚模式是定时器 AF；RM0090 第 8.3.11 节明确 AF 模式仍可通过 IDR 读取引脚状态。因此“TIM 已启动”和“Hall 走 GPIO 解码”并不矛盾。
5. 当前 Hall 读取的是原始 GPIO IDR，不经过定时器 IC1Filter/IC2Filter。迁移为普通数字输入不会因此丢失原本由 TIM 为 Hall 提供的滤波；外部输入滤波仍需保持。
6. 当前原型通过 `HALL_AB_M0_TEST` 把 M0 原 Hall 三脚明确设为数字上拉输入，AB 则借 PA15/PB3/TIM2。该原型不能代表已烧录板的实际配置，也不能直接充当新版双轴固件。

## 定时器和其他功能

- TIM1/TIM8：保留两轴功率 PWM 与采样时序。
- TIM2：保留 PB10/PB11 的 AUX/制动 PWM，不能一边使用同一定时器做 AB 计数一边保留原有 PWM 时基。
- TIM3/TIM4：分别接两轴 AB，GPIO Hall 不占这些定时器通道。
- PA0/PA1 UART，PB8/PB9 CAN，PA11/PA12 USB，PA13/PA14 SWD，PC10/PC11/PC12 SPI，PA15/PB3 外部片选：全部保持原引脚。
- 电流、母线及温度采样脚保持原引脚。
- 霍尔继续周期采样时无需新增 EXTI。若改用 EXTI，六脚编号为 2/3/9/4/12/15，六路之间没有端口选择冲突，但仍需重新审核通用 Step/Dir、index、其他中断配置；共享 NVIC 入口不等于 EXTI 输入冲突。

TIM9 复核：PA2/PA3 对应 TIM9_CH1/CH2，但 RM0090 第 19.4.2 节将 SMS=001/010/011 列为 Reserved，没有原生正交编码器模式；映射到 TIM2/TIM5 时它们是 CH3/CH4。当前工作区以及本次读取的 ST CMSIS F405 头文件的 `IS_TIM_ENCODER_INTERFACE_INSTANCE` 宏包含 TIM9/TIM12，与手册不一致，不能以该宏或 HAL 参数校验通过作为硬件支持依据。本方案完全不依赖 TIM9/TIM12。

## 固件必须适配的事项

1. PA2/PA3/PC4 对应 GPIO3/4/5，`Board/v3/Inc/board.h:49` 的默认表将它们设为 ANALOG_IN。必须改为数字输入并处理旧 NVM GPIO 模式恢复，禁止串口/PWM/模拟配置覆盖新 Hall 输入。模拟模式会关闭数字输入路径。
2. PB12 在截图为 NC，但旧代码 `Src/gpio.c:138` 把它设为输出，`board.cpp:381` 的旧驱动复位路径会拉低再拉高。必须从最早初始化开始移除 PB12 的旧使能输出用途，再将其作为 Hall 输入，不能在启动输出后才补改。
3. PB12 不在当前 `gpios[]` 的 17 项通用 GPIO 表中，不能假设存在可直接使用的 GPIO 编号。可使用明确的板级输入配置，或有计划地扩展表。
4. 将 Hall 引脚定义与 AB 引脚定义分开；M0/M1 的 timer 指向 TIM3/TIM4。旧 ENC_Z 网络继续作为第三路 Hall，不启用 index 订阅。
5. 当前 `Firmware/tup.config` 启用单轴原型；其轴号检查、M1 禁止使能、SPI/制动禁用、固定 GPIO 模式等路径必须在新版双轴方案中重新适配。仅关闭原型开关也不会自动得到 Hall+AB 融合功能。
6. 保持 Hall 顺序、电气电平和外部滤波；新区分 AB 与 Hall 后重新进行对应标定和两轴验证。不能把未知 5 V 推挽输出或差分信号直接假定为合适的 MCU 输入。

## 时序与尚未验证的部分

源码的 168 MHz、3500、RCR=2 对应 8 kHz 控制/采样节拍，即 125 us。`board.cpp:519` 调用 sampling_cb，`main.cpp:348` 逐轴采样。各 GPIO 端口和 CNT 是顺序读取，不是硬件同时锁存；原 Hall 已经跨端口，本次迁移不会首次引入跨端口采样，但融合设计仍需处理快照一致性和固定读取偏差。

Hall 每机械圈有 6p 个状态边沿，边沿率为 p*n/10 Hz（p 为极对数，n 为机械 rpm）。若沿用旧评估记录中的 20 极对、250 rpm，则单轴 500 边沿/s，平均每个扇区约 16 次采样；这是条件性估算，不能代替最高实际转速、最短扇区宽度和噪声测试。

AB 由 TIM3/TIM4 硬件计数，不要求每个 AB 边沿触发 CPU 中断。双轴融合算法的执行时间、首次参考初始化峰值、通信负载下 deadline、输入电路和连接器仍需实测。本次确认的是硬件资源可行性及固件适配点，不是已经完成双驱验收。

## 外部依据

- [ST DS8626：STM32F405RG 数据手册，LQFP64 引脚与 AF 映射](https://www.st.com/resource/en/datasheet/stm32f405rg.pdf)
- [ST RM0090：第 8.3.11 节 AF 模式 IDR 读取，第 19.4.2 节 TIM9/12 SMS](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
- [ST CMSIS F405 头文件：宏与手册不一致的交叉核对项](https://raw.githubusercontent.com/STMicroelectronics/cmsis-device-f4/master/Include/stm32f405xx.h)
