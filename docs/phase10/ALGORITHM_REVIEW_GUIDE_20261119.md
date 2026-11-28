# ESP-EXO 算法审查导读（2026-11-19）

## 版本与审查目标

基线：`codex/archive-0.11.23`，提交 `17cd13ffc429e3b592def15cf0331c79bb44bcad`，strategy 12。
当前：在该基线上的本地未提交源码候选，版本标识 0.11.24 / strategy 13。尚未完成目标固件构建、烧录或人体复测。包内 baseline 与 candidate 必须分开评价，不能把当前源码当成记录时设备正在运行的代码。

目标：改善双侧髋关节助力与步态的时序匹配，抑制穿戴间隙导致的电机自驱动假步态。**必须保留正常步态的连续逐周期助力，不接受周期性停助力探测或走几步强制停助力。** 连续性不表示每时刻必须有非零力矩，也不取消故障停机。

现场条件：只有电机反馈和主控板传感器，没有独立大腿 IMU、足底压力或绑带接触力传感器。记录顺序是原地抬腿后停住，准确停腿时刻未知。

## 先看这些文件：纯算法完整集合

以下路径均相对于对应版本源码根目录。

| 阅读顺序 | 文件 | 审查内容 |
|---|---|---|
| 1 | `main/include/exo_adaptive.h` | 输入/输出、状态、参数、故障枚举；单位与左右约定。 |
| 2 | `main/exo_adaptive_config.c` | 实际 walking preset、相位峰值/宽度、增益、力矩/功率/速度窗口。不要把全零 default 当成运行参数。 |
| 3 | `main/exo_adaptive.c` | 主状态机：输入验证、捕获/锁定、停走、相位选用、方向判定、置信度、淡入和最终算法力矩。优先审查。 |
| 4 | `main/exo_adaptive_event.c` | 事件确认、周期估计、walking 几何相位、方向切换与停止判据。优先审查。 |
| 5 | `main/exo_afo.c` | 自适应频率振荡器及谐波状态更新。 |
| 6 | `main/exo_adaptive_profile.c` | 屈髋/伸髋高斯助力轮廓及相位到力矩映射。 |
| 7 | `main/exo_adaptive_safety.c` | 幅值、变化率、正负功率、角度和速度限制。 |

**不能只看 `exo_afo.c`。** 正常 walking 分支的输出相位来自事件模块的测量几何相位，AFO 仍更新，但不等于直接拿自由振荡相位产生最终助力。请沿 `corrected_phase` → profile → desired → limited 追踪。

当前 runtime 虽填充电机反馈力矩字段，纯算法尚未用它实现人体意图/交互力矩观察器；主控板 IMU 也没有作为这个 AFO 主输入进入上述计算链。不能因为设备有传感器或结构体有字段，就推断已经做了多传感器融合。

## 要判断实际穿戴表现，还必须看输出全链路

```text
RS01 CAN 反馈 → hip_joint 坐标/零位 → sensor_snapshot 时间与有效性
→ control_loop 的 100 Hz 调度
→ adaptive_runtime → adaptive engine → assist 策略结果
→ system 输出许可 → controller / command_composer
→ hip_joint 关节到电机映射 → RS01 CAN 命令
```

| 文件组 | 不能遗漏的原因 |
|---|---|
| `main/exo_adaptive_runtime.c`、对应头文件 | 源时间戳、反馈新鲜度、左右时间差、授权、配置、日志及算法与固件连接。 |
| `main/exo_control_loop.c`、`main/exo_sensor_snapshot.c`、`main/gait_estimator.c` | 实际调用顺序、重复/过期反馈、坐标变化、旧步态估计与新策略关系。 |
| `main/exo_assist.c`、`main/exo_system.c` | 选中策略与实际执行策略、START/STOP、运行授权及故障状态。 |
| `main/exo_controller.c`、`main/exo_command_composer.c`、`main/exo_joint_command.c` | 建议力矩能否成为最终输出，叠加、二次限幅、同周期一致性。 |
| `main/hip_joint.c`、`main/exo_config.c`、`main/exo_wear_zero.c`、`main/exo_factory_direction.c` | 左右电机映射、正负方向、单位、穿戴零位和标定。 |
| `main/rs01_driver.c`、`main/include/rs01_motor_profile.h` | CAN 编码、反馈缩放、控制模式和电机量程。 |
| `main/include/exo_adaptive_deployment.h`、`main/Kconfig.projbuild`、`sdkconfig` | walking/bench/trial 编译分支及实际力矩上限。 |
| `main/exo_afo_trace_wire.c`、`main/exo_telemetry.c` | 日志字段到底代表测量、算法建议还是已发送命令。 |

以上 `.c` 应连同对应 `.h` 阅读；审查包直接保留整个 main 目录，避免缺依赖。

## 请对方重点回答的问题

1. **闭环自激**：电机驱动编码器，再被当成步态输入，是否构成持续注能反馈？仅靠摆幅/速度能区分人体主动运动和电机带动吗？在没有独立腿部传感器的条件下，需要哪些可辨识模型、观测量及实验？
2. **时机和连续性**：事件滞环、角度滤波、几何相位、方向门控、高斯轮廓、slew 与功率限幅叠加后，是否产生延迟、换向断续或骤降？必须同时检查低速、小步幅、变速、不对称和停走恢复。
3. **当前候选的误抑制**：冻结摆幅参考和 6°/20° 等工程阈值，会不会削弱真实小步幅、疲劳后步态？不能只用大幅正弦测试判定通过。
4. **运行与数据一致性**：反馈源时间、控制周期、零位变更、左右映射、速度与角度差分以及状态授权，有没有导致误停、错向或复用旧输出？
5. **验证充分性**：哪些结论仅有离线证据，哪些需闭环台架/人体真值？请给出可复现的反例、触发条件、相关文件/函数和建议，而不是只列通用优化方向。

## 已知结果与未解决项

完整记录、论文/专利/项目来源和修改说明见 `docs/phase10/AFO_CONTINUOUS_FIX_20261119.md`。

- 13 组原生 C 回归、215 项网页测试通过；原正常步态逐周期连续性断言保留。
- 同一 1 Hz 正弦输入下，换向后首次有效伸髋命令由约 120 ms 提前到 40 ms。尚非人体舒适度结论。
- 小幅编码器假运动可被抑制，但大幅电机自振仍未解决。示意被动模型 576 例中，停主动输入后仍有晚期正功的例数由 330 降到 274，最坏正功却由 248.54 J 增至 252.23 J。必须检查这些反例，不能据回归通过宣称已解决。
- 原始记录 388 个 BLE 时刻、约 10 Hz；没有电机反馈力矩通道、没有准确停腿标签，也没有 100 Hz USB trace。不能以插值回放当作现场闭环重建。
- 模型参数不是穿戴者辨识结果，阈值不是实测间隙；记录中的角度是电机反馈，命令力矩不是人体接触力。

## 本地审查包布局与复现

- `candidate/`：打包时工作树的 main、构建配置、原生回归和回放工具、当前说明。
- `baseline/`：上述基线提交的 main 与构建配置。
- `comparison.patch`：基线到当前 main 与构建配置差异。包含现有工作树差异，不仅限于本轮 AFO 修改。
- `evidence/`：已有原生测试文本日志、汇总、时序图、原记录概览和被动模型结果；不包含编译器或可执行文件。
- `MANIFEST.json`：版本及包内文件 SHA256，可确认对方审查的是同一份快照。

本包用于算法审查，不是完整网页项目或可直接烧录固件。原始 CSV/JSONL 未放入包中；如果需要独立重算现场数据，再提供原始记录。网页测试结果属于此前完整工作区验证，不由本包复现。部分报告保留原工作区绝对路径，包内请使用相对路径和 evidence 对应文件。

进入 candidate 后，Python 3 + C11 编译器可运行：

```sh
python3 tools/afo_native_regression.py output/native --compiler gcc
```

也支持 clang、zig（`--compiler` 可填写绝对路径）。此命令只运行主机测试，不访问设备。绘图/记录回放另需 `tools/afo_recording_requirements.txt` 中依赖及原始记录。

请对方先审查 baseline 中现场实际运行的算法，再评审 comparison.patch 和 candidate；分别列出原有问题、候选修复有效性、候选新引入的问题和仍无法验证的假设。
