# 辅助 AFO 第一批实现与验证（2026-11-27）

本批在当前工作区源码上实现；未 reset、checkout 或覆盖原有大量改动。未访问设备、未烧录、未启动实机助力。下文的助力/命令回放全部使用 host fakes，不能代表设备实际固件。源码、这次隔离编译产物、设备固件是三个不同状态。

## 重新核对的原实现

- `exo_control_loop.c` 在传感快照之后、系统许可计算之前调用 `exo_observation_runtime_update`。当前控制配置开启 `CONFIG_EXO_OBSERVATION_SHADOW` 和 `CONFIG_EXO_PHASE_ESTIMATOR_CONTROL`。
- 第一层 `exo_motion_observation` / `exo_geometry_observer` 发布 A 时间相位和 B 二维相图映射相位。`exo_phase_estimator_prepare_input` 仍要求 B 有 `EXO_EVIDENCE_TIME_MAPPING_VALIDATED` 才可用于几何更新。
- `exo_phase_estimator_update` 是已有相位—频率估计器；`exo_phase_control_update` 检查其输出有效性，并另外计算许可。最终参考不是第五种估计算法。网页现有 A、B、内部预测、最终有效参考四类波形没有修改。
- 旧 adaptive 的 `raw_phase` 来自 `afo[].phase_rad`，并非不受事件影响的自由振荡：第一次完整同侧周期可初始化相位、频率及谐波系数；后续同侧周期可施加限速频率约束；walking 分支还有限速相位校正。walking 的旧 `acos` + 方向相位与 B 的二维 `atan2` 不同。
- 旧 `corrected_phase` 在 walking 中先混合旧几何与 AFO；共享参考分支随后覆盖为主链路的参考，必要时 `frequency_hz` 也会改写为共享参考频率。不能复制这些字段后改名为独立辅助 AFO。
- 旧 runtime 使用控制采集时间检查调用间隔，以源时间去重并计算 AFO 的实际更新间隔。walking 支持至多 50 ms 的源间隔分段积分；其控制调用间隔仍受旧配置 `maximum_dt_s` 限制。源有效性还包括在线、故障、50 ms 时效、时间/计数单调性等。
- 旧 `permit=0` 不会在观测前直接重置 AFO：STOP 故障在观测之后加入；permit 变化主要清助力渐变、重授权及运动许可历史。因此助力关闭但正常运动时，旧 AFO 原本可以更新。急停、输入/时钟/坐标异常、部分工作窗口越界、AFO 配置变化、停止处理则会清除/重置旧 AFO；静止分支可能重复 reset。它仍与旧助力状态管理耦合，不用作新辅助状态的生命周期管理器。

## 本批实现

新增 `main/exo_afo_observer.c`、`main/include/exo_afo_observer.h`。左右各维护一个 `exo_afo_t`，直接调用现有 `exo_afo_reset/update`；没有复制或重写内核，也没有修改旧 adaptive、事件算法、主估计器、相位控制器或输出保护。

新增实例使用固定的观测参数：0.3–2.5 Hz，初始 1 Hz，phase/frequency/amplitude gain 为 4/8/3，输入尺度 20°。这些参数独立于助力配置，只是本批可重现的诊断设置，不是实测最优参数。

输入是只读传感快照和同帧第一层事件，没有 permit、助力输出、最终参考写指针。`exo_observation_runtime_update` 在已有估计器更新之后调用辅助实例；没有任何辅助结果反馈到主估计器或许可。配置关闭整个 observation runtime 时，辅助路径也不运行。

输出含：

| 字段组 | 含义 |
| --- | --- |
| source/output identity | 坐标 reset epoch、position epoch、源反馈计数、源时间、快照 sequence、时钟 ID |
| `sample_us` / `output_us` | 最后实际积分样本时间 / 本次控制采集发布时刻；不把旧样本冒充当前预测 |
| `oscillator_phase_01` | 现有 AFO 内核的自适应振荡坐标，以基频 cosine 为原点约定；不是纯自由振荡，也不是 A 时间相位 |
| `reference_phase_01` | 该振荡坐标经同侧屈髋峰事件对齐后的辅助相位；独立 valid，不是最终控制参考 |
| frequency / rate | 当前估计频率与相邻有效源样本上的估计变化率；初始化/重置/重复样本的变化率为 NAN、valid=false |
| reconstruction / residual | 当前谐波系数重建的角度、未裁剪角度残差、指数加权残差 RMS，单位为度 |
| residual timing | tau=0.5 s，累计有效积分支持时长、当前代次起止样本时间；这是指数窗口，不是硬截断滑动窗口；约 95% 权重位于最近 1.5 s |
| lifecycle | acquiring / tracking / lost / stopped，数据有效性、时效、原因、初始化代次与 reset 原因 |
| event provenance | 对齐事件 ID、发生 te、确认 tc、事件源 epoch、映射原因及本帧更新标志 |

同一个源身份重复读取不会积分、不延长残差支持时间、不产生变化率。源时间和计数必须同时前进；矛盾签名、回退、非法时间、NaN/超范围角度、离线、源故障和过期使该侧失效。允许的积分 dt 为 1–50 ms；超出范围重新初始化当前正常样本并进入获取，不跨异常间隔算导数。只在源/坐标连续性恢复后重新获取；左右独立，坐标全局 epoch 变化则按输入定义重置两侧。

数据新鲜度按 `captured_us - source_us <= 50 ms` 判断。正常数据下，位置差分的 50 ms 一阶平滑速度持续 1 s 未超过 3°/s，辅助状态转 stopped，停止振荡学习。静止后只继续观察位置；达到运动阈值才重新初始化一次。这个停止判据仅用于辅助诊断，不取代主运动管理，也未验证为所有慢速/小幅步态的最优阈值。

Tracking 暂定为：连续有效积分至少 2 s、残差 RMS < 5°、基频幅值 >= 2.5°。已经 tracking 后拟合不达标转 lost，但不会清主参考或撤销许可；这些门限是诊断规则，不是标定置信度或步态识别完成的证据。

## 相位映射与同源证据

辅助实例不使用事件初始化振荡器、不施加事件频率约束、不施加事件相位 nudging。`event_initialized_oscillator`、`event_corrected_oscillator` 均明确为 false；正常振荡相位本身仍受 AFO 角度残差驱动的相位适应影响。

只接受同快照、同坐标代次、同侧源身份的已确认完整周期屈髋峰。64 个有效源样本历史用于查找事件发生时刻 te 的振荡相位；te 位于相邻有效样本间时做圆周插值。映射偏移使该 te 的参考相位为 0，绝不把 tc 当作峰发生时刻，也不修改内核。缺历史时拒绝映射，超过 1.6 个事件周期未刷新时映射过期，输出 NAN。这个历史插值是事件时间对齐的内部计算，不生成缺失波形样本。

每次事件可以更新独立的参考偏移，因此参考可能发生映射跳变，使用 `mapping_updated` 追溯；振荡状态不跳变。`time_mapping_validated=false` 始终成立：峰对齐不等于验证了非线性振荡进度到 A 时间相位的全周期映射。后续不得未经同一时间和相位域对齐，直接把 A 与它作相位误差比较。

`evidence_mask` 声明位置及同源峰锚定，A/B/AFO 没有被合并为三份独立置信证据。变化率是估计器频率适应的导数，可能包含跟踪误差；不能直接称为真实人体节奏加速度。初始化的伪变化率明确排除。

## 发布与内存

原 `exo_observation_runtime_snapshot_t` 布局保持不变，避免扩大控制/遥测的多个旧快照副本。新接口：

```c
bool exo_observation_runtime_auxiliary_snapshot(exo_afo_runtime_snapshot_t *out);
```

独立辅助状态及 work/published 副本只在 init 时 `calloc` 一次，此后无周期分配；重复 init 复用内存。整体有 4 KiB 编译期预算。若分配失败，主 runtime 初始化和主链路继续工作，辅助 snapshot 返回 false 且 `allocation_failed=true`，不存在 fallback。

采用独立接口的实际原因：本次第一次固件链接发现，把辅助状态静态嵌入所有旧快照会使既有 DRAM 段超出 3384 字节。没有缩小旧记录缓存、删除历史字段或开启未经验证的 PSRAM。改为初始化时一次分配，使用 ESP-IDF 的普通可读写数据 heap；实际设备可用 heap 和 WCET 仍须后续仅观测运行验证，不能由 host 测试或链接成功推断。

目标编译器实测：辅助 context 为 2928 字节，单份发布结构 504 字节，整体初始化分配 3936 字节（不含 allocator 元数据）；旧主快照仍为 1592 字节。相对此前现有控制构建，静态 BSS 增加 8 字节。辅助 update 自身栈帧 128 字节，所调用旧 AFO 内核自身栈帧 128 字节；这不是完整调用树栈高水位。主机 100000 次双侧更新（无事件）的平均 CPU 耗时约 0.6 微秒，不能换算为 ESP32-S3 WCET。

辅助发布与主观测发布共用 runtime 的短临界区；主 control 的发布仍在原控制调用中。读取两个接口后必须校验 sequence、coordinate epoch、output/captured time，不能仅按读取先后配对。`execution_us` 和 `maximum_execution_us` 为辅助单独计时，原 runtime 总计时也包含辅助开销。

## 验证与边界

执行 `python3 tools/motion_observation_regression.py output/afo-aux-20261127/regression`：14 组原有及新增 C 回归，使用现有 Zig C 编译器、`-O2 -Wall -Wextra -Werror -pedantic` 和 UBSan。新增测试为 `afo_observer_test.c`、`afo_observer_chain_test.c`。

- 双侧 1 Hz / 1.2 Hz、各 20°幅值的 40 s 合成输入，最后 1499 帧两侧全部有效且有事件映射。频率 MAE 约 0.000033 / 0.000039 Hz，角度重建 RMS 0.524 / 0.629°。
- 有/无第一层事件的两个 AFO 内核逐样本字节一致，证明事件只改变参考映射；另测 te/tc 分离、圆周插值、事件代次错误、映射过期与缺历史拒绝。
- 测试重复样本、矛盾签名、源时间在未来/回退、快照时钟回退、源/电机故障、NaN、过小/过大 dt、独立恢复、position/reset epoch、异步采集延迟及内核数值异常。
- 停顿期间不重复初始化；恢复运动后重新获取；对侧持续跟踪。另有 1→1.4 Hz 渐变测试，检查变化率积分与频率实际变化一致，且没有初始化跳变混入。
- 4000 帧实际主链路双路回放：一侧加源故障、重复数据、间隔异常、坐标变化、停顿/恢复，加入变速及高频扰动，并切换许可/急停输入。主 A/B、估计器全部输出、最终参考及许可、旧 adaptive 输出逐帧字节一致；五元最终命令逐字段一致，均有 2235 个非零侧命令。固定相同逻辑 phase permit epoch；host 助力 fixture 自身的递增授权编号仅供模拟输出模块使用。
- 回放中辅助有效侧帧 6041，未授权时仍有效 924；辅助无效而主许可保持 218。基线路径注入辅助初始化分配失败，确认不影响主链路。全部是 host 模拟，无设备输出。

固件使用既有 0.11.42 控制配置的副本隔离编译，结果及日志在 `output/afo-aux-20261127/`，没有修改根 sdkconfig 或覆盖旧固件包。版本字符串未作为新发布版本递增，以构建目录和 manifest 哈希区分此本地验证构建。具体大小、源文件哈希及开销见同目录 `verification.json`。

算法验证仅覆盖上述合成信号与故障回放，尚不能证明真实变速、转弯、不对称、坡道/楼梯等条件下的收益。没有设备运行时堆余量、栈高水位和 WCET 结论；没有反馈更新、额外助力否决、IMU 接入或第三层模式识别。

## 第二批接续点

1. 从 `exo_observation_runtime_auxiliary_snapshot` 获取独立结果，在 `exo_control_loop.c` 的同帧记录出口按 sequence、坐标代次和控制时间关联主观测、phase trace、auxiliary。源时刻/采集时刻均保留，不能直接把源时刻相位重标为控制时刻相位。
2. 新增独立 wire/schema/capability，与现有 observation/phase trace 协议并存。传 `source_us/sample_us/output_us`、源计数/代次、初始化 generation、状态/原因、独立 phase validity、频率/导数及其 dt、重建/残差窗口、事件 te/tc/ID 和 mapping_updated；不直接 memcpy C 结构作为线格式。
3. 网页在原四类波形之外增加第五类“AFO 参考相位”，绑定 `reference_phase_01/reference_valid`。未映射、失效、代次断点及缺帧明确留空，映射刷新标记可追溯；不借用旧 adaptive.corrected_phase，不补线。原始振荡相位可在逐帧详情单独查看。
4. 将动态指标、时间语义及上述来源写入同步记录和回放索引；保留旧记录兼容性。A 与 AFO 相位比较功能应等待显式的时间/相位域校准规则。
5. 第三批再使用有标签的稳态、变速、转弯、不对称、停顿和启停记录评估诊断门限及辅助价值；第四/五批才接入同步 IMU、多分量状态管理，并评估有界反馈。枚举或接口不等于识别完成。
