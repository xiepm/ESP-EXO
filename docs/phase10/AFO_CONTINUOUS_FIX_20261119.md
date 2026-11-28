# 0.11.23 基础上的连续 AFO 候选：0.11.24 / strategy 13

状态：源码候选，主机验证通过；尚未完成 ESP-IDF 目标固件构建、烧录或人体复测。**大幅电机自振误判尚未彻底解决，不能把本候选当作已经修复全部假步态问题的固件。**

用户要求正常步态连续助力。本候选没有周期性撤助力、固定脉冲到期停助力或“走几步再验证”的机制。原有逐周期双向助力连续性测试保持不变。

## 本次记录能说明什么

输入：`/home/xpm/Downloads/exo-walk-2026-11-19T09-26-25.929Z-9324ed19.csv` 及同名 JSONL。基线提交 `17cd13ffc429e3b592def15cf0331c79bb44bcad`，设备记录版本 0.11.23、strategy 12。

- 388 个 BLE 采样时刻，主控时间跨度 39.111 秒，约 10 Hz。JSONL 只有 session 与 sample，没有 USB trace、首次故障快照或实际控制配置快照。
- 用户确认顺序为原地抬腿后停住，但没有确切停腿时间；只有电机反馈和主控板传感器，没有独立腿部/接触传感器。
- 左右非零助力命令采样分别为 120、25；命令范围左侧 −12.411～12.516 N·m，右侧 −9.641～11.949 N·m。这里只统计命令，不能视为人体受力。
- 左右各有 41 个速度采样超过现有 400°/s 工作边界。左侧极值约 −665～680°/s，右侧 −582～586°/s。不能为了连续性放宽这个保护，也不能从 10 Hz 插值认定 100 Hz 真实触发序列。
- 28.581 秒起关联到 `AFO_REARM_REQUIRED` 的异步状态。缺少首次故障快照，不能确定实际触发帧或原因，更不能自动清除重新授权要求。
- 电机反馈力矩两侧均缺失 388 个采样：本次选择 mask=0x7b，未订阅力矩通道。无法用这份记录拟合电机动力学或验证人机交互力矩观察器。

分析与图表：`/home/xpm/EXO/output/afo_20261119/analysis_summary.json`、`recording_overview.png`、`continuous_timing.png`。原始记录保持不变，SHA256 写入分析结果。

## 实际修改

1. **相位换向与步态事件确认分离。** 原实现同时用 5° 极值确认滞环决定当前半周期方向。确认之前实际已反向，几何相位仍沿旧方向，方向保护会切掉助力，确认后再较快进入新方向。现在相位方向由因果角度差分滤波速度判断；事件计数、周期可靠性仍使用原滞环，不降低事件确认要求。
2. **连续摆幅置信度。** 首次锁定、尚未助力时冻结摆幅参考 `R=max(20°, measured_span)`；输出期间不允许电机自己造成的波动把该参考越学越小。最近完整摆幅低于 `max(6°,0.35R)` 时增益为零，到 `max(12°,0.7R)` 平滑恢复到 1。幅度很小的编码器周期不再直接对应完整的高斯助力峰值。
3. **低速平滑减力。** 用电机速度与角度差分滤波速度中较小的幅值，超过原速度门槛 3°/s 后在 17°/s 宽度内平滑增益。方向不一致、速度归零、硬故障仍立即零输出。置信度下降是输出上限，旧 slew 历史不能延长失去运动依据后的力矩。
4. 完全停止或新授权时重新取得摆幅参考；左右独立，没有新增强制反相、强制同步或共同停助力条件。
5. 新源码身份为 0.11.24 / strategy 13，前端同步支持校准、原能力约束及 USB。USB 腿 flags 的 bit 5 表示已锁定但摆幅/低速置信度正在衰减；原有位与 wire 布局不变。
6. 网页默认订阅电机反馈力矩（0x7f）；添加“开始抬腿/行走”和“双腿已停住”人工记录标记。标记只有主机点击时间，不伪装为硬件真值，也不控制电机。

以上 6°、20° 与比例参数均为工程候选阈值，**不是这位穿戴者的实测间隙**。较小步幅可能减弱助力；需要带标记的数据复核。冻结参考解决小幅波动被重新放大的一个机制，不构成人体意图识别证明。

## 验证与反例

- 13 组原生 C 回归：core、fault、walking、observer、continuity、motion_confidence、integration、active500、active15000、lock、regular、usb_trace、trial。保留原有正常步态逐周期双向助力断言、变速/非正弦轨迹、停止后恢复、最大力矩、速度/角度工作边界、失效反馈锁存、STOP/START、USB 环形记录测试。
- 新测试：5.8° 峰峰值周期运动不能起助力；完整步态逐渐缩小后不能把摆幅参考向下重训；10/10 连续稳定周期都有双向输出；相位换向不必等待 5° 事件确认。
- 在相同的 1 Hz、40° 峰峰值正弦输入、15 N·m 上限和稳定周期下，首次伸髋命令超过 0.1 N·m 的时刻从峰值后 120 ms 提前到 40 ms。**这是特定模拟输入的时序改进，不是舒适度或真实停腿响应的测量。**
- 215 个网页测试、TypeScript 检查、网页构建通过。回放解析/插值回归通过。
- 原记录用“角度差分速度”和“记录速度”分别做条件回放。两者结果差异很大，记录速度模式会触发主机输入一致性锁存。这说明低频插值不能重建现场控制周期；不据此声称右腿故障已修复或选择看起来更好的曲线。

### 没有隐藏的失败案例

`tools/afo_passive_plant.c` 对 576 组示意惯量、阻尼、弹性、助力上限和停腿相位进行闭环敏感性试验：前 8 秒外部规定运动，随后完全取消主动输入，由电机命令与被动弹簧/阻尼驱动。参数没有用本人的腿或绑带辨识。

停止主动输入后的第 10～20 秒仍注入超过 0.001 J 正功的案例：0.11.23 为 **330/576**，连续候选为 **274/576**。最坏正功从约 248.54 J 变为 **252.23 J**，没有全面改善。该结果不能转化为真实发生概率，也不能作为人体安全或舒适性结论。它明确否定了“只用这两处运动学修改就解决全部自激”的说法。

因此目前交付的是可复现的连续性与时机修正候选、对小幅假运动的抑制和未解决范围；**不建议据此直接进行 15 N·m 穿戴复测**。

## 研究依据与取舍

检索日期 2026-11-19，针对工程问题的定向检索，不是系统综述。查询包括 adaptive oscillator / hip exoskeleton / stopping、self-excited oscillation、sensorless interaction torque observer、OpenExo 和 Hypershell sensors。

| 来源 | 本项目采用的判断 |
|---|---|
| [Kang 等，Online Adaptation Framework…，IEEE T-RO 2025，DOI 10.1109/TRO.2025.3595701](https://pmc.ncbi.nlm.nih.gov/articles/PMC12435548/) | 作者在局限中指出大助力引发机械间隙运动、假峰值及性能恶化反馈循环。不能让受助力污染的运动自动充当学习真值。 |
| [Choi 等，Compact Hip-Force Sensor…，Sensors 2018，DOI 10.3390/s18020566](https://www.mdpi.com/1424-8220/18/2/566) | 电机电流估算力矩包含惯量、摩擦与间隙等影响，不等于绑带处人体交互力。下一步观察器需有动力学/传动模型与实测验证。 |
| [Sensorless Estimation of Human Joint Torque…，2023，DOI 10.3390/jsan12040053](https://www.mdpi.com/2224-2708/12/4/53) | 无额外力传感器的状态观察器是可研究路线，但论文的建模/轨迹控制场景不能直接替代本机参数或验证。未把未知惯量、摩擦任意填入实时控制。 |
| [EP4210910B1 原专利](https://patents.google.com/patent/EP4210910B1/en) | 对照编码器、步态事件、相位估计和误差修正结构。专利描述不是人体有效性证明；本次没有移植其中 DWT 算法，也不作实施自由判断。 |
| [OpenExo 原项目](https://github.com/naubiomech/OpenExo)及[髋力矩控制文档](https://theopenexo.readthedocs.io/en/latest/ProportionalHipMomentController.html) | 该控制器依赖脚趾/脚跟 FSR，且文档标记仍在开发。不能删除这些观测条件后直接宣称等效。 |
| [Hypershell 官方资料](https://ca.hypershell.tech/blogs/news/common-misconceptions-about-exoskeleton-technology) | 官方描述使用陀螺仪、气压计、惯性单元等十余个内部传感器及运动算法。资料支持连续自适应助力方向，但不公开足以复现的完整算法，也未证明“仅两个电机编码器即可达到同样效果”。不把营销响应时间当作本机性能。 |

## 下一轮所需证据

保持现有硬件优先，研究“电机实际反馈力矩 + 角度/速度 + 主控运动数据”的连续观察器，分离电机自身驱动、传动摩擦/惯量与外部作用。当前代码没有已辨识的惯量、摩擦、绑带弹性参数；本次日志也没有电机力矩和真实停腿标签，无法可信地标定、验证这一步。

下一段数据需先连接 USB 诊断、核对同一 bootId，记录电机力矩，分别标记开始抬腿和双腿停住，保留完整 JSONL；记录低助力与零助力对照，避免只用同一受助力污染的轨迹验证自己。USB 打开可能导致设备重启，应在开始运行前连接并核对状态。若要继续评价“腿静止、机器还动”，仍需可核对的真实腿部动作标签；主控板 IMU 不等同于独立大腿 IMU。

## 复现入口

```sh
.venv/bin/python tools/afo_native_regression.py output/afo_20261119/continuous_native --compiler .venv/lib/python3.12/site-packages/ziglang/zig
.venv/bin/python tools/test_simulate_afo_recording.py
.venv/bin/python tools/simulate_afo_recording.py /home/xpm/Downloads/exo-walk-2026-11-19T09-26-25.929Z-9324ed19.jsonl --output output/afo_new_replay --compiler .venv/lib/python3.12/site-packages/ziglang/zig
.venv/bin/python tools/afo_session_summary.py /home/xpm/Downloads/exo-walk-2026-11-19T09-26-25.929Z-9324ed19.csv output/afo_20261119
```

完整日志保存在 `/home/xpm/EXO/output/afo_20261119/continuous_native/` 与 `continuous_replay/`。较早 `native/`、`candidate_replay/`、`plant_candidate.csv` 是已撤销间歇方案的探索证据，不能作为当前候选验证结果。现有板上原版 0.11.23 和固件归档未写入或修改。
