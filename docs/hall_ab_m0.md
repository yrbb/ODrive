# v1.1 双轴编码器适配

新版 75100/EG3113/INA240A1 板将 Hall 与 ABZ 分开。M0、M1 各用自己的 Hall、ABZ、计数器和标定数据，可以同时选择 Hall+AB，也可以选择不同模式。两个电机功率通道均已启用。

## 构建与模式选择

使用 `Firmware/tup.config.v1_1`，板型为 `CONFIG_BOARD_VERSION=v3.6-56V-v1.1`。板型负责引脚、电平和驱动器差异；所有编码器方案都编入固件，运行时由各轴 `encoder.config.mode` 选择，不再使用单轴测试构建开关。旧板目标 `v3.6-56V` 保留旧硬件映射，不能刷入新版板。

| 模式 | 枚举值 | 输入和 CPR |
| --- | --- | --- |
| INCREMENTAL | 0 | 本轴 A/B；可选 Z/index；CPR 为四倍频后每机械转计数 |
| HALL | 1 | 本轴专用 Hall A/B/C；CPR = 6 × 极对数 |
| SINCOS | 2 | 两个不同的有效模拟输入；CPR = 6283 |
| ABZP | 4 | 本轴 AB/Z + PWM 电角度启动参考，见 [ABZP 说明](abzp.md) |
| HALL_AB | 3 | 本轴专用 Hall + 本轴 A/B；CPR 为 AB 四倍频计数；不用 Z |
| SPI_ABS_CUI | 256 | 共享 SPI3、独立 CS；CPR = 16384 |
| SPI_ABS_AMS | 257 | 共享 SPI3、独立 CS；CPR = 16384 |
| SPI_ABS_AEAT | 258 | AEAT-8800-Q24 配成 12 位 SSI，CPR = 4096 |
| SPI_ABS_RLS | 259 | 共享 SPI3、独立 CS；CPR = 16384 |
| SPI_ABS_MA732 | 260 | 共享 SPI3、独立 CS；CPR = 16384 |

已有枚举值保持不变。Hall+AB 不再限定 axis0，原有 SPI 和 SINCOS 模式保留。Hall+AB 要求 HIGH_CURRENT 电机、关闭 sensorless、`controller.config.load_encoder_axis` 等于本轴编号；非法配置拒绝标定或闭环。

## 接线

| 轴 | Hall A / B / C | AB A / B | Z |
| --- | --- | --- | --- |
| M0 / axis0 | PC4 / PB12 / PA3 | PB4 / PB5，TIM3 | PC9 |
| M1 / axis1 | PC13 / PC14 / PA2 | PB6 / PB7，TIM4 | PC15 |

旧图与新图中的 ABZ MCU 引脚相同；变化是新增六根专用 Hall 引脚，原共享 Hall/ABZ 接口只承担 ABZ。Hall 的 A/B/C 依次对应状态位 0/1/2。两轴 AB 均为 TI12 四倍频、16 位计数器；运行时差分处理回绕。每轴 Hall+AB 独立保存正反方向边沿表、CPR、极对数和方向，不借用另一轴端口。

SPI3 使用 PC10/SCK、PC11/MISO、PC12/MOSI，CS1 为 PA15/逻辑 GPIO7，CS2 为 PB3/逻辑 GPIO8。默认 axis0 CS7、axis1 CS8；两个 SPI 编码器不能配置成同一 CS。CS 引脚上电为带上拉输入，SPI 模式确认资源不冲突后才置高并输出。不同 SPI 协议通过仲裁器逐笔设置时序，DMA 错误或启动失败释放任务，避免堵住另一轴。

AEAT 原枚举保留并补齐 SSI 解码：12 位位置 + Ready/MHI/MLO + 偶校验；传感器应预先配置 12 位 SSI，SSI_SPI_SEL 保持 SSI 模式。该版本不支持其他分辨率帧长，CPR 不符会被拒绝。时序依据 [Broadcom AEAT-8800-Q24 数据手册](https://docs.broadcom.com/doc/pub-005892)。其它 SPI 模式仍按各自原有 14 位位置协议工作。

SINCOS 需要将两个可用 ADC GPIO 设为 ANALOG_IN。新板 GPIO3/4/5 已由专用 Hall 占用，不可作用户输入；可用 GPIO1/2（PA0/PA1）时必须关闭 UART A。这对模拟输入为共享物理资源，两轴需要两套独立 SINCOS 时不能凭空增加端口。

新板禁用与专用 Hall 冲突的 UART B、I2C 和旧 DRV 片选/使能动作。EG3113 无旧 DRV 故障寄存器，相关查询返回无效哨兵。启动保持两轴 IDLE，并关闭自动启动动作、Step/Dir 和 sensorless。TIM1/TIM8 保留互补 PWM、死区及原电流/母线/制动联锁；GPIO 初始化先设置两轴 HIN 低、LIN 高，再交给定时器。复位至 GPIO 初始化前的实际引脚电平仍需硬件保证并测量。

## 切换模式及配置迁移

NVM 配置版本统一为 **7**（包含旧板 `v3.6-56V`），旧配置不会直接加载。刷写前导出参数；刷写后按实际母线、制动电阻、电流/温度检测和电机参数恢复配置并重新标定，不能恢复旧 `pre_calibrated` 标记或旧 Hall 表。新旧板目标使用同一配置结构，但硬件映射不同，切换板型也应擦除旧配置并重配。

模式切换流程：

1. 两轴进入 IDLE，确认电机已解除使能。
2. 修改选中轴的 `encoder.config.mode`、CPR、引脚及电机参数。模式 setter 清除本轴旧编码器标定及就绪状态。
3. 保存并重启。模式/CS 的修改使当前启动周期禁止重新使能；即使改回原模式也不能绕过重启。保存配置会重启整板，因此另一轴也需停止。
4. 回读两轴配置，按所选模式执行必要的电机及编码器标定。只对有效结果设置 `pre_calibrated`，再次保存、重启并确认就绪。

不支持运行中热切换。INCREMENTAL 和 ABZP 标定阶段可以启用 `use_index`；其它模式使用各自启动参考。Hall 和 Hall+AB 的极性标定读取新专用 Hall GPIO；Hall+AB 的 offset 标定读取本轴 AB，随后执行双向 Hall 边沿标定。完整标定序列现在包含此最后步骤。

## Hall+AB 双轴标定工具

`tools/setup_hall_ab.py --axis 0` / `--axis 1` 选择目标轴；`--both` 先标 M0 再标 M1，同一组电机参数应用于两轴。参数不同的电机必须分别执行。每次保存重启后回读目标轴配置及结果，也核对另一轴参数和已标定 Hall 表未被改写。首次失败立即停止，不继续下一轴。

脚本会使电机双向转动，最终停在 IDLE，不命令闭环运动。四阶段依次为电机 R/L、Hall 极性、AB offset、双向 Hall 边沿表；每阶段检查有效结果，而不只等待返回 IDLE。运行期间使用主机喂狗，异常退出尝试停止两轴。

示例只展示参数形式，电流、极对数、电压阈值及回灌参数必须按实物确定：

```sh
PYTHONPATH=tools python3 tools/setup_hall_ab.py --axis 0 \
  --cpr 16384 --pole-pairs 20 \
  --calibration-current 5 --current-limit 5 \
  --resistance-calib-max-voltage 2 \
  --bus-min 20 --bus-max 32 --regen-current 0
```

将 `--axis 0` 换为 `--axis 1` 即为 M1；换为 `--both` 顺序标定两轴。多个设备时指定 `--serial`。只有已接匹配制动电阻时才传 `--brake-resistance`；省略保持板上现有制动设置。`--regen-current` 是流入电源的净回灌电流上限，不能代替电源和制动电阻的能量校核。

静止上电时 Hall 提供初始电角度区间，AB 提供后续精细运动；正常运动越过足够 Hall 边沿后才进入 `hall_ab_phase_locked`。位置计数不因相位纠偏被重置。电机、更换接线、CPR 或极对数变化后需重新标定。

## 编译和软件检查

```sh
cd Firmware
cp tup.config.v1_1 tup.config  # 保留本机已有工具链路径设置
make build
```

`Odrive.ioc` 仍是旧板 CubeMX 模板，不能重新生成后覆盖当前板级适配。接口构建始终合并 `odrive-interface.yaml` 与 `hall_ab_interface.yaml`，不再随测试开关改变接口形状。使用本仓库工具/枚举，Hall+AB 枚举值为 3。

宿主机测试（仓库根目录）：

```sh
python3 tools/test_setup_hall_ab.py
python3 tools/test_merge_hall_ab_interface.py
python3 -m unittest tools.test_v11_gpio tools.test_adc_prefetch_profile tools.test_encoder_modes tools.test_spi_arbiter
c++ -std=c++17 -O2 -DDOCTEST_CONFIG_IMPLEMENT_WITH_MAIN \
  -IFirmware/doctest -IFirmware/MotorControl \
  Firmware/Tests/test_hall_ab.cpp -o /tmp/odrive-hall-ab-tests
/tmp/odrive-hall-ab-tests
```

没有 Tup/FUSE 挂载能力时可在干净临时副本中用 `tup generate --config tup.config hall_ab_build.sh`，再执行 `sh -e hall_ab_build.sh`。不要把生成的 autogen 文件覆盖回源码目录，否则可能与正常 Tup 生成规则冲突。

## 实板验收范围

软件测试不代表电机台架已通过。烧录后先不使能功率，分别检查两轴 Hall 状态、AB 正反计数/回绕、Z/index 和 SPI 读数；示波器检查复位/空闲/故障时两轴 HIN/LIN、死区和制动输出。然后限流逐轴完成标定和低速正反转，再验证双轴同时运行、不同编码器模式组合及保存重启。核对 Hall/AB 断线、非法跳变、SPI 校验/超时故障以及另一轴不受干扰，并测量双轴采样/控制时序余量。

`hall_ab_m0_28v_config.txt`、`hall_ab_m1_ab_28v_config.txt` 及 analysis 内旧实测文档属于历史记录，不能作为当前双轴新板通过验证的依据。

双轴延迟、CPU/RAM/Flash 和高速约束的静态评估见 [性能评估](v1_1_encoder_performance.md)。

## 双 Hall+AB 阶段的软件验证记录（ABZP 合入前）

- 35 项宿主机 Python 测试通过，覆盖双轴标定流程、另一轴配置/边沿表保留、模式切换、GPIO、接口及 SPI 队列/协议错误处理。
- Hall+AB C++ 算法 13 组测试、1,552,687 条断言通过，包括两轴 tracker/标定独立性。
- 新板 `v3.6-56V-v1.1` 与旧板目标 `v3.6-56V` 均完成 ARM 构建；最终 CS 配置临界区修正后，两目标重新编译 encoder 并链接通过。
- Python/Arduino 枚举重新生成，已有数值不变；源码/配置已无单轴测试宏及其构建配置项；差异空白检查通过。
- 本机 Tup 生成完整脚本后异常退出，已在干净临时副本核对生成规则并执行全部编译/链接。保留了生成日志、完整编译日志、最终重编译日志及 SHA-256 清单。
- 构建仍有已有的 newlib 系统调用桩、RWX 段提示，接口生成器有 Python 转义提示，宿主机旧 doctest 有弃用提示；没有新增 C/C++ 编译诊断。

本轮新版产物位于 `Firmware/build/v1.1-dual/`，包含 ELF/BIN/HEX/MAP 与 `manifest.json`。该目录与之前单轴产物分开。BIN 为 392,664 字节，SHA-256 为 `2ffcc4b032cd530918c288c1313f9a3ed46f237d169bd89417ed9c35a2f7b91a`。

未烧录、未进行 USB 实机流程、双轴电机运行或最坏实时性测量。软件通过不能代替本页列出的实板验收。
