# 双轴 Hall + 完整 ABZ 补充复核

日期：2026-09-16。对象：STM32F405RGT6，LQFP64。仅设计评估，未修改固件或 PCB。

已根据用户确认方案整理为 [V2 完整交接版本](hall_abz_v2/README.md)，包含新版封装图、改线表、64 脚清单及固件适配要求。本页保留为方案推导记录，实施以 V2 表为准。

## 原接口的实际含义

原 M0 三线是 PB4/PB5/PC9，M1 是 PB6/PB7/PC15。每组三线可以接三相 Hall，或者接增量编码器 A/B/Z。Hall 模式读取三路 GPIO 状态；ABZ 模式由 TIM3/TIM4 CH1/CH2 计数，Z 由 GPIO EXTI 处理。CubeMX 的 Encoder Mode 表示 AB 硬件配置，不代表三相 Hall 被编码器模式正确解码；通用初始化开启定时器也不代表 Hall 算法使用 CNT。

两种传感器同时工作时，每轴需要六根独立输入，不能把 Hall 输出与编码器输出并接。两轴总计 12 根，相比原六根增加六根；图中八个空闲 GPIO 足够。

## 完整 ABZ 成为确定需求后的优先分配

为保留原 ABZ 的 MCU 引脚映射、index 路径与接口用途，优先把原六根 ENC 全部用于 ABZ，并将六根 Hall 移到空闲 GPIO。与之前只要求 Hall+AB 的方案相比，这是需求扩展后的另一种分配。

| 信号 | M0 | 封装脚 | M1 | 封装脚 | 处理方式 |
|---|---|---:|---|---:|---|
| ENC A | PB4 | 56 | PB6 | 58 | AF2，TIM3/TIM4 CH1 |
| ENC B | PB5 | 57 | PB7 | 59 | AF2，TIM3/TIM4 CH2 |
| ENC Z | PC9 | 40 | PC15 | 4 | EXTI9 / EXTI15 |
| Hall U | PC4 | 24 | PC13 | 2 | GPIO 输入 |
| Hall V | PB12 | 33 | PC14 | 3 | GPIO 输入 |
| Hall W | PA3 | 17 | PA2 | 16 | GPIO 输入 |

占用六个原 NC：PA2、PA3、PC4、PB12、PC13、PC14。剩 PB2、PD2。原 UART PA0/PA1、CAN、USB、SPI/外部片选、SWD、双轴 PWM、制动、ADC 保持。

两根 Z 的 EXTI 编号为 9、15，无互斥；六根 Hall 如未来需要 EXTI，编号为 4/12/3 和 13/14/2，也互不重合。当前 Hall 仍可沿用周期 GPIO 采样。其他可配置 GPIO/中断使用需在整板配置冻结时检查。

保留原 MCU 引脚映射不等于已经确认连接器电气兼容：连接器实际针序、电压、输入滤波带宽仍须核对。若原接口调理仅针对低速 Hall，不能直接认定高速 AB/Z 波形合格。

## 与上一版方案的关系及布线取舍

- 若优先保持上一版 Hall 分配：M0 Hall=PC4/PB12/PC9，M1 Hall=PC13/PC14/PC15，则可新增 M0_Z=PA2、M1_Z=PA3。资源同样够，但 Z 改到新 MCU 引脚，原三线 ENC 的完整 ABZ 映射不再保留。
- 本文优先方案保留 PB4–PB7 的两组 AB 及 PC9/PC15 的旧 index 网络。M0 新 Hall 的 17/24/33 脚位于封装下侧至右下侧；M1 新 Hall 的 2/3/16 脚在同一左侧，但并不相邻。
- M1 PA2 与 PC13/14 距离较远，沿安静逻辑区引线，避免 HSE、ADC 和功率回路。若实际布局证明 PD2(54) 更合适，可用 PD2 替代 M1 Hall W 的 PA2；代价是增加 GPIOD 采样及清理旧 nFAULT 用途，剩余空脚改为 PA2/PB2。不能只凭原理图认定这项替换更优。
- Z 频率通常低，但脉宽可能很窄，按传感器最短脉宽和最高转速设计调理；不要复制 Hall 的大 RC。使用 EXTI，不能仅用 8 kHz 软件轮询捕获 Z。
- 新 Hall/ABZ 的输入保护、电平转换、返回地和测点沿用主复核中的原则；若使用每轴六门施密特器件，六门恰好处理 A/B/Z/HU/HV/HW，所有反相和 Z 有效边沿须在固件中明确。

完整 PCB、连接器位置、层叠及输入电路仍缺失，因此这是资源与封装层面的优先候选，未完成真实布线最优性比较、ERC/DRC 或实板验证。

## Z 的固件与精度边界

RM0090 的编码器接口使用 TI1/TI2；Z 可接外部中断，不要求占用 TIM3/TIM4 第三通道，也不增加另一组编码器定时器。EXTI 后由软件处理 index 与硬件在 Z 边沿精确锁存/清零计数器是不同能力。如要求最高速度下单计数级零位重复性，需实测中断延迟、优先级、AB/Z 相位和滤波误差；必要时另行设计硬件捕获路径。

当前仓库 Hall+AB 原型不能直接启用 Z：

1. `Encoder::setup()` 强制 `use_index=false`。
2. `set_idx_subscribe()` 在 MODE_HALL_AB 下取消 index 中断。
3. `update()` 将 `use_index=true` 视为不支持的配置。
4. 旧 `enc_index_cb()` 会改变位置计数/就绪状态，不能直接用于运行中的 Hall+AB 融合。

适配时分开维护 Hall 电角度基准、连续 AB 计数及机械 index 偏置；Z 事件不得造成 FOC 相位或位置命令意外跳变。保留两轴独立 index_gpio 和 Hall GPIO。PC9/PC15 在本文方案下是 Z，不再作为 Hall W。

PA2/PA3/PC4 的旧模拟默认配置，PB12 的旧 EN_GATE，PC13/PC14 的旧 DRV8301 片选以及相关运行期访问都必须清理。还需解除现有单轴台架对 M1、制动和 SPI 的限制，才能兑现双轴与其他原功能同时保持。

已有电机接线记录只给出 A/B 和三路 Hall，未引出 Z。新版预留 Z 只能支持实际提供 Z 的传感器，不能为当前电机凭空增加真实 index。

## 依据

- [ST DS8626：引脚与复用](https://www.st.com/resource/en/datasheet/stm32f405rg.pdf)
- [ST RM0090：编码器接口、GPIO 与 EXTI](https://www.st.com.cn/resource/en/reference_manual/rm0090-stm32f405415-stm32f407417-stm32f427437-and-stm32f429439-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
- 本地 `Firmware/MotorControl/encoder.cpp`、`Firmware/Board/v3/board.cpp`、`Firmware/Board/v3/Src/gpio.c` 及 `docs/hall_ab_m0.md`。
