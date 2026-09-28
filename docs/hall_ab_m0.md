# M0 Hall + AB 台架原型（hall_ab 分支）

## 2026-09-28 现场更正：另有 Z 输出

本次板号 `3887375F3335` 的编码器型号未知，用户确认 Z 已接 M1 编码器口 Z（PC15）。下文 MT6835 型号及电机 12 针针序属于此前记录，不能据此认定本次编码器型号或 Z 的电机侧针号。此次实测正反方向相邻完整 Z 周期均为 16384 个 AB 计数，确认当前配置应使用 16384 CPR。

当前原型支持可选的 **Hall+ABZ 圈内补偿**：上电只订阅 PC15 的 Z 上升沿，保持 IDLE，绝不主动搜索 Z；收到正常运行命令后，首次 Z 之前使用校准后的 Hall 扇区 PLL，首次 Z 之后以连续相位接入补偿后的 AB 增量。Z 不调用 `set_linear_count()`，不重置用户位置，也不恢复掉电前的多圈位置。`use_index` 仍须保持 false。

首次 Z 后，补偿同时作用于换相与控制器的位置/速度反馈。位置在首次参考时保留当前坐标偏置，再以补偿后的增量和独立 PLL 更新；`shadow_count` 和 `count_in_cpr` 仍是原始 AB 计数，不能直接把它们的差分视为线性机械速度。清错丢失 Z 时保留坐标偏置，再次遇到 Z 不重置位置。PLL 使用小范围跟踪误差，避免累计浮点计数损失速度精度。

2026-09-28 的第一版只补偿 FOC 角度，未补偿伺服反馈，导致速度环追逐周期性编码误差；现已补齐，两条路径使用同一模型。NVM 保持 v4，不需要重新校准，既有 Hall 表及模型继续有效。未遇到首次 Z 前仍使用原始 AB 位置/速度和 Hall 换相；此阶段没有机械零位可用于圈内校正。

补偿模型是方向无关的 2×2 椭圆校正矩阵，正反转的 Hall 迟滞由原有两组边沿表处理；不在换向时切换矩阵。模型去除常量旋转分量，在非实时线程预计算 256 点 LUT，控制中断仅插值。模型必须来自当前传感器/安装的测量，不能给其他电机直接套用。更换编码器、磁铁或安装位置后要重新采集和拟合。

- `set_hall_ab_compensation(a,b,c,d,enable)`：仅 axis0 的 Hall+AB 模式、IDLE 且未使能功率级时接受；修改后清除 Hall 表及校准标记，需要完整重校。模型随配置保存；`hall_ab_compensation_a/b/c/d/enabled` 可读回。
- `hall_ab_z_referenced`：本次计数会话已被动遇到 Z。`hall_ab_compensation_active`：已使用补偿 AB 运行参考；未遇到 Z 时为 false，Hall 参考仍可 ready。
- `hall_ab_z_edges/count/delta/timestamp_ms/hall_state`：最新 Z 的事件号、16 位原始计数、相邻事件有符号模 65536 差值、时间和原始 Hall 状态。反转后再次跨同一 Z 的差值不是整圈计数。该诊断差值不能直接用于 >=32768 CPR 的整圈测量。
- `set_hall_ab_z_monitor(True/False)` 只控制额外的同步 Hall 跳变记录，不关闭运行所需的 Z 订阅。打开时清空 Hall trace，保留 Z 统计和参考。仅 IDLE 使用。
- `hall_ab_diag_samples` 和 `get_hall_ab_diag_sample(i)`：最多 1024 个同步 Hall 跳变；bits 8..23 为 TIM4 计数，bits 0..2 为原始 Hall。满后停止追加，无效索引返回 UINT32_MAX。停止运动并关闭记录后读取。

首次 Z 之后，后续 Z 仅核对位置，不重新锚定相位。Z 与预测偏差超过 8 个原始计数，或已有参考后单向净运动超过 1.5 圈仍未遇到 Z，会触发相位错误并停机。允许换向后在同一 Z 附近反复经过。原有 Hall 非法跳变、AB 丢计数、边沿相位失配保护仍保留。

本次实测 CPR=16384、20 极对、每圈两次稳定失真；原始 Hall 边沿误差超过 2 rad，实测四圈回放在补偿后低于 0.2 rad。详细记录见 `analysis/hall_ab_z_diagnosis_20260928.md` 及本次补偿验收记录。

本分支现使用 **M0 Hall 接口接 UVW、M1 编码器接口接 AB（PB6/PB7、TIM4）**，M0 三相驱动电机，TIM2 恢复原制动电阻 PWM。仅用于当前 75100/EG3113/INA240A1 自定义板、`v3.6-56V` 构建的单电机验证，M1 功率输出继续禁用。

2026-09-17 接线迁移前的版本已提交为 `c979bf3f`；它使用 CS1/CS2 和 TIM2，并禁用了制动。2026-09-15 的标定与空载测试均属于该旧布线，见 [实测记录](../analysis/hall_ab_adc_noise_20260915.md)。2026-09-18 新 M1 AB / 恢复制动固件已烧录，在实际约 30.2 V、3 A 校准电流、5 A 运行限流、2 Ω 耗散开启条件下完成四阶段校准及保存重启回读。5 A 校准尝试曾触发相电流保护，尚未重测速度/力矩闭环。见 [本次实测](../analysis/hall_ab_m1_calibration_20260918.md)；迁移实现见 [实现记录](../analysis/hall_ab_m1_port_implementation.md)。

当前电机参数已由用户确认：**MT6835，16384 CPR，20 极对**。这里的 CPR 是 AB 四倍频后的每编码器机械圈计数，配置直接填 16384，不再乘 4；等效每圈 4096 个 AB 信号周期。电机引出 A/B 和三路 UVW Hall，没有引出 Z 或 SPI。本次参数确认只更新说明和主机测试参数，不改变固件控制算法。

Hall+AB 现在必须通过 `CONFIG_HALL_AB_M0_TEST=true` 显式启用，配置示例为 `Firmware/tup.config.hall_ab`。关闭或省略该选项会恢复稳定基线的控制路径、原通信接口及 NVM 版本 1；这种普通构建需要原来的硬件接线，不能用于本文的 M0 Hall + M1 AB 融合接法。当前工作区的 `Firmware/tup.config` 已启用原型选项。

## 接线

电机动力 U/V/W 接 M0 三相。以下按用户提供的电机 12 针定义，实际连接器正反视图以实物为准。

| 电机针号 / 信号 | 驱动板连接 | MCU / 用途 |
|---|---|---|
| 1 / A+ | M1 Hall/编码器口原 A | PB6 / AF2 / TIM4_CH1 |
| 3 / B+ | M1 Hall/编码器口原 B | PB7 / AF2 / TIM4_CH2 |
| 9 / Hall-U | M0 Hall 口原 A | PB4 / Hall bit 0 |
| 7 / Hall-V | M0 Hall 口原 B | PB5 / Hall bit 1 |
| 8 / Hall-W | M0 Hall 口原 Z | PC9 / Hall bit 2；不再是 index |
| 11 / 5V | 编码器 5V 电源 | 同时供电给编码器和 Hall 板 |
| 12 / GND | 驱动板信号 GND | 共地 |
| 5、6 / RTC+、RTC− | 本原型未接入 | 温度信号不能按数字编码器信号处理 |
| 2、4、10 / NC | 不接 | — |

M1 第三根信号线（原 Z/Hall，PC15）空置，没有 Z 搜索。PA15/PB3 已不承担 AB，启动固定为数字输入；本轮仍保持 SPI 初始化与事务关闭。PA13/PA14 的 SWD 保留。M1 接口的物理针序按板子原理图确认；Hall 输入级若有 RC 或电平转换，需核对 AB 带宽，不能只按 MCU AF 映射判断。

图纸中的 5V 是供电定义，不能由此推断 A/B/Hall 输出电平或输出类型。接板前实测并核对现有输入电路；必要时加合适的电平转换、上拉和信号整形。本固件给 Hall 输入开启 MCU 上拉，不能替代长线接口电路。

## 固件实际行为

- TIM4：PB6/PB7、AF2、TI12、四倍频、输入滤波 4、ARR=65535。由 axis0.encoder 独占，继续使用原有 16 位快照差分。axis1.encoder 的计数后端移到闲置 TIM3，防止其初始化、index 或 set_linear_count 改写 M0 的 TIM4；axis1 不再代表 M1 接口反馈。
- M0 保留原计数、位置/速度 PLL；Hall 只建立和校正 FOC 电角度，纠偏不重置位置计数。A/B、Hall 顺序的方向组合由台架校准识别。
- 上电在 IDLE 连续取得 3 次相同合法 Hall 状态后，以该扇区的校准中心建立电角度；没有主动寻找角度的转动。实际运动发生后，利用 Hall 边沿和 AB 位移缓慢修正初始误差。
- Hall 参考使用正、反方向各 6 个边沿，保留方向相关的迟滞差异。默认纠偏速度上限 1 电 rad/s；超出 0.9 电 rad 的边沿误差、非法跳变、部分卡死故障触发编码器错误并立即解除电机使能。另用未经相位纠偏的 AB 位移核对整电周期行程，避免低速持续丢计数被 Hall 纠偏掩盖；参考建立后，单帧 AB 位移达到 90° 电角度也报错。
- M1 的功率输出被禁用，`Motor::arm()` 也拒绝 M1。最早 GPIO 初始化中将 M1 高侧 PC6/7/8 固定为低，低侧 PA7/PB0/PB1 固定为高（EG3113 LIN 低有效），后续不再切到 TIM8 AF。仍保留 axis1 和 TIM8，因为既有 ADC/PWM 采样时序依赖 TIM8。
- TIM2 恢复稳定基线的 PWM 初始化及 PB10/PB11（CH3/CH4）复用；最早 GPIO 初始化先保持桥臂关闭电平。原制动使能、停机、死区、95% 占空比限制、耗散估算和母线保护计算全部恢复，启动不再强制关闭 enable_brake_resistor。M0 仍受原 brake_resistor_armed 联锁保护。
- SPI 初始化和编码器 CS 输出初始化被屏蔽；传输在编码器调用入口拒绝，原 SPI 仲裁器完全保留。EG3113 不支持的故障寄存器读取在 `get_drv_fault()` 和轴进入 IDLE 的入口返回无效哨兵值。Step/Dir、sensorless、跨轴 load_encoder_axis 均不支持；M0 直接读 TIM4，load_encoder_axis 仍为 0。
- 每次启动强制关闭自动电机校准、index 搜索、offset 校准、homing 和自动闭环。闭环测试需主机明确发出指令。
- 当前测试构建继续关闭 Flash 预取并保留两级缓存，原单次 ADC 采样与控制算法保持不变。旧 CS 原型在 +80/−5 A 下已完成双向 2 turn/s 短测，升向 3 turn/s 时相电流保护仍会触发；恢复耗散并不构成该故障已修复的证据。新布线的配置增量见 [M1 AB + 制动参数](hall_ab_m1_ab_28v_config.txt)，旧 [已测试参数](hall_ab_28v_tested_settings.txt) 仅作为历史记录。

这里的“静止初始化”不等于精确绝对角度。理想等宽 Hall 扇区中心仍有 ±30° 电角度的不确定性，20 极对对应 ±1.5° 机械角；实际由标定扇区宽度和迟滞决定。带载使能时不能保证完全没有位移。也不能恢复掉电前的机械绝对位置或多圈位置。若验收要求是重载下使能也绝对不动，这一方案不能仅靠 Hall+AB 保证。

用户原理图将 PB12 标为 NC，因此不能把旧代码的 `EN_GATE/PB12` 当作实际使能保护。GPIO 接管前的复位阶段，尤其 EG3113 LIN 的关闭电平，需要由板上电路保证并实测确认。

## 配置兼容性

原型 NVM 配置版本为 **4**，新增持久化补偿矩阵及校准表的模型副本。版本 1/2/3 的配置会失效，必须先备份并迁移电流、母线保护和控制参数，再重新校准；不能恢复旧 Hall 表或 `pre_calibrated` 标记。普通构建仍保持版本 1 和原配置布局。补偿默认关闭，只有安装经过测量的有效模型后才启用。所有自动启动动作继续强制关闭。

必须使用本分支的 Python 工具和枚举（`ENCODER_MODE_HALL_AB=3`）。目前只有 M0 的 INCREMENTAL（手动量 CPR）和 HALL_AB 用于此布线；切换模式需要保存并重启。

## 台架校准

1. 先检查线路，M0 可自由连续正反转，母线具备测试所需的回灌处理能力。确认制动电阻实际连接且阻值/功率合适；未接电阻时保持制动禁用。开启功能不能代替验证耗散硬件。
2. 当前 MT6835 的 **CPR 填 16384，极对数填 20**。在 IDLE 手转编码器轴一整圈，核对 `axis0.encoder.shadow_count` 增量绝对值约为 16384，作为接线和计数检查。涉及减速器时要区分编码器轴和输出轴。若此前按 4096 或其他 CPR 校准，必须按 16384 完整重跑校准；更改 CPR 后旧 Hall 表的元数据不再匹配。
3. 运行 `python3 tools/setup_hall_ab.py --help`。实际执行脚本会让电机旋转；不应在受限机构上运行。参数没有预设通用的电流/电压值，填写本台架确定的数值：

```sh
python3 tools/setup_hall_ab.py \
  --serial "$ODRIVE_SERIAL" --cpr 16384 --pole-pairs 20 \
  --calibration-current "$CALIBRATION_CURRENT_A" --current-limit "$CURRENT_LIMIT_A" \
  --resistance-calib-max-voltage "$RESISTANCE_TEST_MAX_V" \
  --bus-min "$BUS_MIN_V" --bus-max "$BUS_MAX_V" \
  --regen-current "$ALLOWED_REGEN_A" \
  --brake-resistance "$BRAKE_RESISTANCE_OHM"
```

以上 shell 变量均需先设置（BRAKE_RESISTANCE_OHM 为已连接电阻的实测阻值）；不提供可误用的通用电压/电流。`--brake-resistance` 为正数 Ω，提供时启用耗散并设置 max_regen_current=0，省略则保留设备已有的制动配置。脚本会在两次保存重启后核对启用状态、阻值和 max_regen_current，不再强制关闭耗散。`--regen-current` 是耗散补偿后的负母线电流跳闸绝对值，默认 0；太小可能触发回灌保护，不能为了避免报错而超过电源能力。脚本在校准期间启用 2 秒设备 watchdog，并在每次状态轮询时喂狗；通信中断后由固件解除使能。确认回到 IDLE 后关闭 watchdog 再保存重启；正式闭环测试需要重新配置并持续喂狗。

可选 `--current-control-bandwidth`（rad/s）与 `--hall-calib-max-error`（电 rad，必须小于 0.5）在省略时保留设备当前值，设置后也会跨重启回读核对。2026-09-15 的旧 CS 接线、无制动 28 V / M0 / 20 极对台架实测通过值为 `--regen-current 0.1 --current-control-bandwidth 100 --hall-calib-max-error 0.3`，校准电流及电流限值均为 5 A。该结果只覆盖台架标定，不代表电源已验证可吸收带载制动能量。详细记录见 [USB/ST-Link 实测报告](../analysis/hall_ab_usb_calibration_20260915.md)。

脚本首先要求 axis0.encoder.hall_ab_uses_m1_port=True，旧 CS 固件或缺少该标识会在修改配置前被拒绝。脚本流程：等待本固件启动完成后才更新的 `system_stats.uptime > 0` 并进入 IDLE → 写模式和台架参数 → 保存重启并再次等待启动完成/IDLE，逐项回读关键参数 → 电机 R/L 校准 → Hall 极性校准 → AB 方向/电角度 offset 校准 → 正反 Hall 边沿校准 → 等待标定后的三次稳定采样，检查全部结果 → 保存预校准标记并重启 → 回读关键参数、标定标记及全部 12 个 Hall 边沿，检查静止 ready 且仍为 IDLE。内部 `fully_booted` 标志没有导出为 USB 属性。固件即使保存失败也可能重启，因此重连成功不能代替回读；首次回读失败时脚本不会发出校准运动指令。

这四个校准阶段由脚本逐个请求已有状态（4、12、7、13），每阶段等待完成并检查错误，共用总超时。返回 IDLE 后还分别确认电机已校准、Hall 极性已校准、offset 参考 ready 且方向合法、Hall 表已生成；取消或未完成时即使没有错误位，也停止后续阶段。固件的 `FULL_CALIBRATION_SEQUENCE` 已恢复原版任务链，不能替代此脚本完成 Hall+AB 标定。扫描距离通过原有 `calib_scan_distance` 参数设置，原 offset 扫描、方向判断和平均公式保留，额外检查与参考发布仅在 Hall+AB 分支执行。

20 极对下，offset 扫描每方向至少 2 机械圈；边沿扫描每方向约 3 机械圈，每个边沿至少收集 20 次重复。标定速度默认 4π 电 rad/s（20 极对约 6 rpm），整个过程通常需约两分钟，脚本默认 240 秒超时。电流不足、CPR/极对数错误、AB 方向不一致、缺边沿、扇区宽度异常、正反迟滞过大或重复性差都会失败，不会保存有效结果。失败或 Ctrl-C 会请求 IDLE；重试应完整重跑校准。

机械/电机接线、Hall 接线、AB 配置或编码器安装关系改变后必须重新校准。CPR、极对数、AB 方向或 Hall 极性与保存的元数据不一致时，固件拒绝使用旧表。

## 测试观察与验收

在 16384 CPR、20 极对下，每计数为 0.02197° 机械角、0.43945° 电角。若编码器轴最高为 250 rpm，四倍频计数率约 68267 次/秒，8 kHz 控制周期平均读取 8.53 个计数的增量。AB 边沿由 TIM4 硬件累计，不增加逐边沿 CPU 中断；现有 16 位差分适用于这一连续采样工况，实际执行时间仍需测量。

在本分支的 `odrivetool` 中读取：

```python
a = odrv0.axis0
a.encoder.hall_ab_uses_m1_port       # 本版应为 True；axis1 应为 False
a.encoder.hall_state                 # 原始三位 Hall
a.encoder.shadow_count              # 连续 AB 计数
a.encoder.hall_ab_calibrated         # 保存的标定表已生成
a.encoder.is_ready                  # 当前电角度参考可用
a.encoder.hall_ab_phase_locked       # 至少 2 个边沿且纠偏剩余量小于 0.02 rad
a.encoder.hall_ab_edges
a.encoder.hall_ab_phase_error        # 最近一次边沿校正前的误差，电 rad
a.encoder.hall_ab_calib_spread       # 标定边沿重复偏差，电 rad
a.encoder.get_hall_ab_edge(0, False)  # 0..5；False 正向，True 反向
dump_errors(odrv0)
```

`phase_locked` 不代表机械位置归零，也不是独立精度认证；静止启动时为 false 是正常的。保存表有效也不代表没有运行时错误，应同时看 `is_ready` 和错误位。

首轮按以下顺序验证：

1. 不使能功率，手转确认计数、正反向、16 位回绕和 6 个合法 Hall 状态。确认 TIM4 只由 M0 使用、M1 功率脚保持关闭、PA15/PB3 不再驱动。按当前配置核对制动浮空状态与受控 PWM，验证 PB10/PB11 的关闭电平、死区和原联锁。
2. 台架完成校准，检查每个边沿的正反差、重复偏差、每圈计数。未通过前不要增加电流硬顶。
3. 断电后换不同停角再上电，确认不发生校准转动，自动进入 IDLE，Hall 静止初始化成功。重复覆盖各扇区及边界附近。
4. 手动进入低电流闭环，逐步验证启动、低速、停转、反转；记录初始扰动、相位误差和收敛时间，再提高速度与负载。控制器增益和电流限值需重新配置，脚本不替代控制器调参。
5. 做受控的断线/非法 Hall/AB 异常注入，确认报错、解除使能且不会自动重启；修复后先 IDLE 再 `clear_errors()`。整电周期校验已覆盖低速持续丢失 50% AB 计数，但默认 0.9 rad 容差仍可放过较小的持续偏差，往复运动也可能延后整周期检查。现有一致性检查不能检测所有传感器故障，不能当作安全功能认证。
6. 记录控制循环执行时间和 deadline 错误。主机仿真不验证 MCU 的 8 kHz 实时余量、线缆抗干扰、真正的 Hall 迟滞或 FOC 带载稳定性。

## 构建与主机测试

使用当前工程的 ARM 工具链、Tup 和 Python 依赖；原型配置为 `CONFIG_BOARD_VERSION=v3.6-56V`、DEBUG/DOCTEST/LTO 均 false、`CONFIG_HALL_AB_M0_TEST=true`。正常环境执行：

```sh
cd Firmware
cp tup.config.hall_ab tup.config  # 首次选择原型配置；已有工具链路径等本地设置需保留
make build
```

2026-09-14 的沙箱环境不允许 Tup/FUSE 挂载，因此当时在临时干净副本中使用 `tup generate --config tup.config hall_ab_build.sh` 生成独立脚本，再用已安装 PyYAML 的 Python 运行代码生成、`sh -e hall_ab_build.sh` 完成同一规则的编译。该轮产物保存在 `Firmware/build/hall_ab/`。2026-09-15 已在允许 FUSE 的本机环境完成正常 `make build` 和随后一次增量构建，正常产物位于 `Firmware/build/`。

若 Tup 报 `autogen/hall_ab-interface.yaml ... already exists ... normal file`，说明该中间文件被外部生成或复制进来，Tup 尚未登记其生成规则。先将**仅这个冲突文件**移到工程外备份，再运行 `make build`，让 Tup 自行重建；不要删除源文件 `hall_ab_interface.yaml`，也无需删除整个 `.tup` 或修改生成规则。临时副本验证完成后，只保留最终产物与验证记录，不应把其 `autogen/` 中间文件回拷到使用 Tup 的工作区。

`Environment variable changed: PATH` 本身是环境变化提示。若后续出现 `No module named yaml`，需要让实际构建子进程使用安装了 PyYAML/Jinja2 的 Python。当前 Mac 已有的环境可这样使用（仅对该次命令生效）：

```sh
cd /Users/yrbb/Work/robot/ODrive/Firmware
PATH="/Users/yrbb/.platformio/penv/bin:$PATH" make build
```

上述命令只编译，不刷写。无需为了本次修复改全局 PATH 或安装另一套依赖。

原 `odrive-interface.yaml` 保持基线内容。开启原型时，构建使用 `hall_ab_interface.py` 把只允许新增字段的 `hall_ab_interface.yaml` 合入临时接口文件；关闭时直接使用原接口。`make all` 按所选配置生成对应 Python/Arduino 枚举。

硬件无关算法测试可从仓库根目录执行：

```sh
c++ -std=c++17 -O2 -DDOCTEST_CONFIG_IMPLEMENT_WITH_MAIN \
  -IFirmware/doctest -IFirmware/MotorControl \
  Firmware/Tests/test_hall_ab.cpp -o /tmp/odrive-hall-ab-tests
/tmp/odrive-hall-ab-tests
python3 -m py_compile tools/setup_hall_ab.py
python3 tools/test_setup_hall_ab.py
python3 tools/test_merge_hall_ab_interface.py  # 需要构建时使用的 PyYAML
```

测试覆盖计数回绕、校准元数据/坏表、静止初始化、4096/16384 CPR、Hall/AB 方向组合、反转收敛、限速纠偏、非法跳变/卡死及跨多极对的正反标定采集。测试输入包含独立的真实角度和量化 AB，而非只把算法输出回灌为输入。

最小侵入调整及后续复核的结果：12 组 C++ 测试、1,552,668 项断言通过，融合算法与上一轮相同；13 组 Python 校准流程测试、3 组接口扩展测试通过，包括四个阶段有错误和无错误返回 IDLE 后，都不能在结果无效时继续。Python 测试使用模拟设备，未证明 USB 实机校准流程已通过。

额外完整编译了稳定基线、功能关闭和原型开启三个版本。关闭功能后，4 个生成接口文件与基线完全相同；95 个目标文件中 2207 个代码段及重定位相同。剩余 6 个定时器初始化函数仅因 `_Error_Handler` 的源码行号变化而产生指令差异，忽略诊断行号后预处理代码一致。可用 `tools/check_hall_ab_baseline.py <基线Firmware目录> <关闭功能Firmware目录>` 复核；两个目录需保留 `hall_ab_build.sh`、生成接口和目标文件。

逻辑及中断时序的详细复核记录见 `analysis/hall_ab_m0_review.md`。

与稳定基线的最终隔离边界、撤回的公共修改和验证证据见 `analysis/hall_ab_minimal_invasion.md`。FOC/PLL 公式保持原版，但 Hall 提供的相位与纠偏速度是新增输入行为；前馈和实时余量仍需台架验证。

实现入口：`Firmware/MotorControl/hall_ab.hpp`（算法）、`encoder.cpp`（采样/标定/FOC 接口）、`Board/v3/Src/tim.c`（TIM4 编码器、TIM2 制动）、`Board/v3/board.cpp` 与 `MotorControl/main.cpp`（固定布线）。原双轴方案评估见 `analysis/hall_ab_dual_axis_feasibility.md`；它不代表本分支已经支持双轴。
