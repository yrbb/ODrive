# ABZP 独立编码器模式

功能移植自本地 `75100-EG3113-ABZP` 分支（`db2a5019`），已适配 v1.1 新板和两轴独立选择。使用 `ENCODER_MODE_ABZP = 4`；没有 `pwm_phase_init` 附加开关，不改变 INCREMENTAL、Hall、Hall+AB、SINCOS 或 SPI 的含义。原有枚举值不变，Hall+AB 错误位保留 10/11，新增 PWM_CONFIG/PWM_SIGNAL_LOST 使用位 12/13。

AB 提供运行时位置/速度，Z 用于首次建立可重复的标定参考，P 是 PWM **电角度**，用于以后上电静止建立电角度。P 不是 STEP 输入，也不是任意机械绝对角度 PWM。P 的映射必须符合每电周期一个角度循环，CPR 必须是极对数的整数倍，`pwm_counts_per_period = cpr / pole_pairs`。例如 CPR=16384、20 极对不满足本实现的整数映射条件；不能为了通过检查填写不真实的 CPR。

## 两轴接线与复用

| 轴 | AB | Z（标定） | 默认 P |
| --- | --- | --- | --- |
| M0 | PB4 / PB5，TIM3 | PC9 | GPIO1 / PA0，TIM5 CH1 |
| M1 | PB6 / PB7，TIM4 | PC15 | GPIO2 / PA1，TIM5 CH2 |

P 仅接受 GPIO1/PA0 或 GPIO2/PA1，两轴不能选同一输入。GPIO7/PA15、GPIO8/PB3 保留给 SPI CS，不再接受作为 P。TIM2 刹车 PWM 保留。P 改接需要实际更改连线；不能只修改配置。

启动时只要任一轴选择 ABZP，就关闭 UART A（UART4），将 GPIO1/2 原有 UART_A 模式转为数字下拉输入配置。P 在编码器 setup 时切到 TIM5 AF2。主机通信请使用 USB 或 CAN。其他功能若占用选中的 P 引脚（STEP/DIR、限位、机械制动、错误输出、模拟输入或普通 PWM 映射），配置校验会拒绝启动。切换回其他模式后若需 UART A，必须显式恢复配置并保存重启。

TIM5 使用自由运行的 32 位、84 MHz 计数器；双边沿由 CCR1/CCR2 硬件时间戳捕获。TIM5 CH1/CH2 请求 DMA1 Stream2/4 Channel6，将对应轴 TIM3/TIM4 的 AB CNT 搬到 SRAM。DMA 与 UART4 共享资源，因此 UART A 不能同时使用。P 不再占 EXTI，两轴 Z 搜索没有原先 PA15/PC15 的 EXTI 冲突，可分别完成标定。

DMA 完成后检查 CCxOF、CCxIF，以及读取 CCR/计数/电平期间出现的新捕获；捕获覆盖、配对不一致或跨越 AB 重置的事件使该帧无效，重新收集启动样本。DMA 错误关闭该轴捕获并报 PWM_CONFIG。DMA 总线仲裁仍有延迟，不能把 AB CNT 的 DMA 读取说成与 CCR 完全同时；其差值不再包含 CPU 中断排队时间。实际误差和过载丢帧率需在板上测量。

资源依据：[STM32 RM0090](https://www.st.com/resource/en/reference_manual/dm00031020-stm32f405-407-415-417-437-455-469-application-note-stmicroelectronics.pdf)，DMA1 请求映射与 TIM2～TIM5 输入捕获/状态寄存器章节。

## 标定与切换

1. 两轴 IDLE，确认参数和接线。选择目标轴 `encoder.config.mode = ENCODER_MODE_ABZP`，设置真实 CPR/极对数、P GPIO；启用 `use_index=True`、`use_index_offset=True`，保持 `pwm_phase_calibrated=False`。保存重启，回读配置。
2. 使用标准电机、index 搜索和 offset 标定建立本轴 AB/Z 参考（完整标定序列也支持 ABZP 的 Z 搜索）。确认 motor/encoder 就绪后分别设置 `pre_calibrated=True`，保存重启。这一步仍依赖 Z；不要恢复别的模式的旧标定。
3. 使用本仓库配套工具拟合 P 与该 AB 参考的关系：

   ```sh
   python -m tools.encoder_pwm_phase_calibrate --serial SERIAL --axis 0 --output /path/to/m0-calibration
   python -m tools.encoder_pwm_phase_calibrate --serial SERIAL --axis 1 --output /path/to/m1-calibration
   ```

   两条命令可按任意顺序分别执行，不应并发。脚本要求目标轴已经处于 ABZP 模式且保存过 AB/Z 标定；它不会静默切换编码器模式。需要本机可工作的 odrive/Fibre USB 环境。
4. 脚本限制电流至不超过 2 A，进行低速双向运动，拟合占空比上下限、方向和偏移。它保存样本和原配置，拟合通过后关闭 `use_index`，置 `pwm_phase_calibrated=True`，检查静止初始化，再保存重启并核对映射及另一轴关键参数。最终保持 IDLE。脚本会转动电机，不能仅当作配置查询运行。

切换模式或 P GPIO 只允许在 IDLE/未使能时进行，修改后 `encoder.reboot_required=True`，必须保存重启；等待重启本身不再锁存 UNSUPPORTED_ENCODER_MODE/ENCODER_FAILED。尝试在此期间使能仍会被拒绝。模式切换清除旧 Hall/PWM/编码器标定。重做 AB offset 会使旧 P 映射失效。P 映射参数只允许在停止时修改，修改即撤销旧 PWM 标定，必须重新确认有效映射。模式切换仍保留另一轴的配置。

## 运行与故障行为

输入接受 500～2000 Hz PWM。16 个一致、有效的新帧建立电角度参考，约需 8～32 ms 再加首个完整帧的采集时间。线性 AB 位置不因初始化而跳变；如果重启期间轴实际移动，线性计数可以不为零。电角度重复不能恢复机械绝对零点或多圈位置。

运行中不持续用 P 修正 AB 位置；P 保持有效性监测。已完成 PWM 初始化后，若有效帧超过 20 ms 未更新且电机正在使能，撤销就绪并报 `PWM_SIGNAL_LOST`、停止电机。静止时恢复有效 P 可重新建立参考；配置冲突、无效映射报 `PWM_CONFIG`。PWM 帧按开头触发的 DMA AB 计数配对；AB/Z 计数重置时丢弃跨越重置的旧帧，避免混入不同参考的样本。

诊断包括 `pwm_valid`、`pwm_phase_initialized`、`pwm_period`、`pwm_duty`、`pwm_invalid_frames`，以及返回同一 PWM 帧/AB 计数的 `get_pwm_sample()`。Z 完成标定后无需每次上电搜索。

双轴 ABZP 新增约 `2 × PWM频率 × 2轴` 个 DMA 完成中断，即 2000～8000 次/秒；AB 计数仍由 TIM3/TIM4 完成，控制周期仍为 125 µs。与 Hall+AB 不同，ABZP 不用 Hall 边沿持续纠偏；两者不能混同为同一种编码器。实际 CPU 峰值和中断抖动仍需实板测量。

## 配置版本与验证边界

统一 NVM 版本为 **7**。此前版本 6 的布局变化已对所有构建生效，旧板 `v3.6-56V` 同样受影响，不仅限 v1.1。此次升级到 7 还强制淘汰基于 EXTI 软件时间戳建立的旧 P 标定。版本不符时固件拒绝加载旧配置并使用 RAM 默认值；不是启动时立刻擦除 Flash。保存新配置才会覆盖旧内容。

刷写前导出参数；新板和旧板都要按实际接线重新配置、标定。不要直接恢复旧 pre_calibrated、pwm_phase_calibrated 或旧 PWM 映射；禁止自动恢复运动启动设置。现有 Hall、ABZ、Hall+AB、SINCOS 和各 SPI 模式保留。

验证覆盖 PWM 时间戳与 DMA 计数配对、捕获覆盖、处理中再来边沿、计数重置、TIM5 回绕、16 帧初始化、双轴独立、信号丢失与恢复、P/SPI/PWM 资源冲突、配置幂等性、SPI 模式 × CPR、SPI 仲裁重入及已有模式回归。未自动烧录或执行实物电机标定。

以下“本轮验证结果”和 2026-11-02 复核修复记录对应此前 EXTI 版本；最新修复及验收结果见 [修复说明](encoder_capture_fixes.md)。

## 本轮验证结果

- 41 项 Python 测试通过，包括两轴校准工具模拟流程和保存后参考异常时禁止运动。
- Hall+AB/PWM 算法共 19 组测试、1,552,776 条断言通过。
- 新板与旧板目标完整编译成功；复核修正中断订阅和故障恢复后，两目标相关源文件重编译、重新链接成功。
- 全部旧枚举常量数值不变；新模式和错误位已同步 Python、Arduino、GUI 名称表和 CAN DBC。
- 差异空白检查通过。正常 Tup/FUSE 不可用，沿用干净副本生成脚本构建；生成器退出异常和既有链接警告保留在日志中。

新版产物位于 `Firmware/build/v1.1-abzp/`，包含 BIN/ELF/HEX/MAP、构建日志和 SHA-256 清单。BIN 为 404,008 字节，SHA-256：`ded3fd11da646141d32392dee5d824d6a0e5e270b147bf5b30150d30910139af`。

同工具链比较：每轴 Encoder 为 952 B，配置为 200 B；两轴 Encoder 总计 1904 B，比上一版增加 256 B。BIN 比上一版增加 11,344 B（约 11.1 KiB）。这些是固定编译占用，选择 ABZP 时不会再分配一次；实际中断耗时和动态堆/栈余量未实测。未烧录、未执行 USB 实机标定或双轴带载测试。

## 2026-11-02 复核修复

Z 中断只锁存边沿计数，控制循环在下一次处理编码器前统一应用参考，避免中断拆开线性/圈内计数更新。圈内参考对应采样时刻，硬件计数保留采样之后的运动；应用参考最多延后一个正常控制周期（125 µs），不再在 EXTI 中直接改写估计器。显式计数重置或模式切换会丢弃旧的待处理 Z 事件。

所有模式的 offset 标定开始时撤销旧就绪/预标定状态，取消或保护故障不得提交新 offset；成功提交与最终检查在同一临界区内。SPI 配置拒绝 CS 与错误输出复用；运行期错误输出仅驱动 STATUS 引脚，并检查实际编码器 GPIO 所有权，防止配置变更后抢占 CS/P。

TaskTimer 的耗时改用 DWT，原 TIM13 帧内起止时间戳保留。此次只修复已有代码级复现的四项；M0 装载截止窗口和 SPI 数据/标志交错仍待验证，未宣称完成实机时序验收。

修复后统一验证：45 项 Python 测试、19 组 C++ 算法测试（1,552,776 条断言）通过；四种旧行为的临时回退均被新测试检出。新旧板型完整构建通过，最终计数修正重编译和链接通过。修复版产物位于 `Firmware/build/v1.1-review-fixes/`，旧版产物保留作对照。NVM 仍为 6，此次未改变配置布局。
