# Hall/AB 台架 USB / ST-Link 排查记录 — 2026-09-15

当前 M0 已完成电机 R/L、Hall 极性、AB offset、正反 Hall 边沿四阶段标定，保存并重启回读通过。最终运行的是排查前的 Hall/AB 固件，诊断代码已全部移除；本次不修改 R/L、FOC、PLL 或 PWM 算法。

## 设备与范围

- 设备序列号 `3860375C3335`，STM32F405，自定义 ODrive 3.6-56V；ST-Link `0667FF494849877187191715`。
- 当前电机 20 极对、MT6835 16384 CPR，使用 M0；用户确认以前同一电机在 axis1、旧固件 Hall 模式运行正常。
- 28 V 台式电源，5 A 标定及运行电流限值、26/30 V 母线保护、正向 2 A 门限。制动电阻停用，M1 功率输出保持关闭。
- 全程校准均有超时及 2 秒 watchdog，按阶段验证结果才继续；未执行应用速度/位置闭环测试。

## 实测定位

| 条件 | 结果 |
| --- | --- |
| 回灌门限 0 A | R 校准初期因估算 Ibus = −32.2 μA 触发保护 |
| 回灌门限 −0.01 A | 快照捕获 −11.7～−15.5 mA |
| 回灌门限 −0.05 A | Hall/AB 路径约 148 ms 触发 −57.1 mA |
| 同一 M0 接线、原版 Hall 处理路径、−0.05 A | 约 149 ms 触发 −55.7 mA；故障不依赖 Hall/AB 传感器处理路径 |
| Hall/AB、−0.1 A | R/L 完整通过；原固件复核也通过 |
| −0.1 A、电流环带宽 1000 rad/s | Hall 极性校准开始即触发回灌保护 |
| −0.1 A、电流环带宽 100 rad/s | Hall 极性和 AB offset 均通过 |
| 标定容差 0.2 rad | 正向边沿扫描结束时拒绝结果 |
| 标定容差 0.3 rad | AB offset 复核及正反边沿扫描通过，最终最大偏差 0.23330 rad |

故障前连续记录中，PWM 使能正常（除启动首帧外），PWM 回调事件号逐帧连续。A 相读数在 125 μs 的相邻采样间出现数安培跳变，DC 零点补偿变化平缓。两轴 IDLE 时直接记录 ADC 转换后的原始电流，M0 B/C 标准差约 0.273/0.272 A，M1 B/C 约 0.280/0.290 A；不能由此认定 M0 单独损坏。

这些记录以及降低电流环带宽后通过标定，支持“过小的瞬时回灌容差 + 电流环放大采样波动”这一解释。估算 Ibus 不是独立母线电流传感器读数，因此没有据此宣称测到了同等实际回灌，也没有确定模拟噪声的物理来源。原 Hall 对照保留了原型的 TIM2、M1 关闭和制动关闭安排，并非整份旧固件的轴间硬件对照。控制事件连续和无时序错误也不等同于完整的最坏时序认证。

ST-Link 从失败后的原固件 RAM 直接读取 `hall_ab::Collector`：

- `failed=false`，Hall 方向 +1，无非法或跳变序列。
- 六类边沿分别采集 59/60/60/60/59/59 次，均超过最少 20 次要求。
- 期望 AB 行程 48663.83 counts，实际 −48781 counts，方向与 AB 校准的 −1 一致，幅值偏差 0.2408%，低于 2% 门限。
- 六类边沿最大离散偏差 0.207～0.22454 rad，失败项为原 0.2 rad 重复性门限。调整为 0.3 后通过。在线相位门限仍为 0.9 rad，扇区几何和正反迟滞检查保持原样。

## 最终持久化配置与结果

| 参数 | 保存值 |
| --- | --- |
| `config.dc_max_negative_current` | −0.1 A |
| `axis0.motor.config.current_control_bandwidth` | 100 rad/s |
| `axis0.encoder.config.hall_ab_calib_max_error` | 0.3 rad |
| `axis0.motor.config.phase_resistance` | 0.3522398174 Ω |
| `axis0.motor.config.phase_inductance` | 0.0008911059 H |
| `axis0.encoder.config.direction` | −1 |
| `axis0.encoder.config.hall_polarity` | 0 |
| `axis0.encoder.hall_ab_calib_spread` | 0.2332965434 rad |
| 电机 / 编码器 `pre_calibrated` | True / True |

R/L 为本次固件标定结果，不等同于精密仪表测量。另一次诊断版 R/L 为 0.35577 Ω / 0.51432 mH，电感结果存在明显差异；低电流信噪比和转子位置等影响尚未分离，未宣称高精度参数识别。

重启回读确认：两轴 IDLE、两路功率未使能、所有检查的错误为 0，`motor.is_calibrated=True`、`encoder.is_ready=True`、`hall_ab_calibrated=True`。12 个边沿与保存前逐项一致。没有发出启动运动；重启后 AB count 在观察窗口内保持 0。此时 `hall_ab_phase_locked=False`、`hall_ab_edges=0` 是正常的静止 Hall 初始参考状态，后续正常运动中的 Hall 边沿才会细化参考；不表示恢复了机械绝对位置。

此验证覆盖台架标定及静止重启恢复，未覆盖带载运行、高速或再生制动，也未确认台式电源的持续回灌能力。−0.1 A 是本台架的已验证标定门限，不应解读为任何电源都支持的通用额定值。当前板已保存标定；首次配置模板中的 `pre_calibrated=False` 会清除标记，不需在当前设备整份重放模板。

## 软件、备份与验证

- 原程序 SHA-256：`8a3c00cc12ee803fd126446f80c2fdcf09ea3de9aeaffc9ff8409cf4fedb0b60`。最后正常构建与排查前完全一致。
- 刷写前完整 1 MiB Flash 备份；刷回原程序后完整读回，程序逐字节匹配，NVM 在诊断阶段未变；全部校准成功后才保存最终配置和标定。
- `tools/setup_hall_ab.py` 修复对未导出的 `fully_booted` 的读取，改用此版本启动完成后才发布的 `system_stats.uptime > 0`。测试先复现 AttributeError 再修复。
- 脚本新增可选的电流环带宽和标定容差参数，省略时保留设备值，保存重启后校验；15 项主机测试通过。更新当前 28 V 配置模板及使用说明。
- 临时固件、采集脚本、完整 Flash、NVM、故障前轨迹、Collector 原始 RAM 和保存/重启核验 JSON 位于 `Firmware/build/hall_ab_diagnostics/20260915/`（构建目录，Git 忽略）。

官方资料也指出 DC 电流估算带有噪声，需要留出容差；回灌门限应符合电源能力：[ODrive 硬件配置](https://docs.odriverobotics.com/v/latest/manual/hardware-config.html)。此处引用仅用于解释原则，具体算法和全部判定以本地 0.5.6 衍生源码及实板数据为准。
