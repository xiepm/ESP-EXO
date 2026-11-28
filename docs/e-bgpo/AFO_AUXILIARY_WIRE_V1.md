# 辅助 AFO 同步记录协议 v1

2026-11-27，本地 0.11.42 验证构建。以 GET_PHASE_STREAM capability 和记录 schema 为准，不能仅凭版本号判断。

## 协商、时序与兼容

GET_PHASE_STREAM ACK detail bit6（64）表示支持辅助 AFO 同步追溯；控制配置当前 detail=127。START_TELEMETRY channel word bit11（0x0800）选择该扩展，要求已有 bit12 phase trace、bit13 A/B observations、GAIT_PHASE 通道及 5/10 Hz。旧请求不设置该位时发送格式保持原样。新网页只在设备明确声明 bit6 时设置 bit11。

既有 type9 样本包在选择此扩展后使用 type13（其余字节完全相同），声明该采样时刻预期有主追溯和辅助 AFO 追溯。type6/7 A/B、type10 核心估计/许可、type11 主估计器动态状态、type8 主追溯字段不变。原旧 AFO 状态查询和异步记录字段不改名、不覆盖。

新增 type12，每帧 20 字节：byte0=1，byte1=12，byte2=side(0/1)，byte3=page(0..23)，byte4..5=stream u16，byte6..9=sample u32，byte10..19=五个 LE u16 words。每侧恰好 120 words、24 页。浮点采用 IEEE754 binary32，低 word 在前，NaN 表示不可用。64 位事件 ID 保留全部位，网页以十进制字符串保存/显示；不转换为浮点整数。

主采样键为网页会话 + stream + sample；辅助页还按 side/page 组装。输出时间取同控制帧 captured_us；源 source_us、最后积分 sample_us 和 output_us 分开。相位、重建、残差属于 sample_us，**不外推为 output_us 相位**。网页源相位横坐标相对主控轴回移 `(sample_us-output_us)`；游标/逐帧选择仍通过采样键查看同一发布帧。

## Words 布局

索引均从 0 开始；u32 占两 word，u64 占四 word，f32 占两 word。

| Word | 类型 | 字段 |
|---|---|---|
| 0,1 | u16 | schema=1，长度=120 |
| 2,3 | u16 | flags，生命周期 state |
| 4,6 | u32 | 控制源快照 sequence，坐标 epoch |
| 8 | u64 | output_us |
| 12,14,16,18 | u32 | source_epoch，position_epoch，source_count，source_age_us |
| 20,24 | u64 | source_us，sample_us |
| 28,30,32 | u32 | generation，reasons，reset_reason |
| 34 | u64 | initialized_us |
| 38,39,40 | u16 | oscillator_origin，reference_origin，mapping_reason |
| 41 | u16 | 保留 0 |
| 42,46,50 | u64 | mapping_event_id，事件 te，确认 tc |
| 54,56 | u32 | mapping_event_epoch，evidence_mask |
| 58,62 | u64 | residual_start_us，residual_end_us |
| 66,68,70 | f32 | sample_dt_s，frequency_hz，frequency_rate_hz_s |
| 72,74,76 | f32 | oscillator_phase_01，reference_phase_01，reference_offset_cycle |
| 78,80,82 | f32 | reconstructed_angle_deg，residual_deg，residual_rms_deg |
| 84,86,88 | f32 | residual_tau_s，residual_support_s，fundamental_amplitude_deg |
| 90,92,94,96 | f32 | cosine_deg[0..3] |
| 98,100,102,104 | f32 | sine_deg[0..3] |
| 106,108 | u32 | 辅助 observer execution_us，maximum_execution_us（不含 BLE/打包耗时） |
| 110,111 | u16 | clock_id=1 单调微秒，window_flags |
| 112,113 | u16 | window_ticks，invalid_ticks |
| 114 | u32 | window_start_sequence |
| 116,117 | u16 | window_new_samples，window_mapping_updates |
| 118,119 | u16 | 保留 0 |

flags bit0..13 依次为：present、data_valid、fresh、oscillator_available、valid、reference_valid、new_sample、frequency_rate_valid、initialized_this_sample、mapping_updated、time_mapping_validated、event_initialized_oscillator、event_corrected_oscillator、allocation_failed。

state：0 无数据、1 获取、2 跟踪、3 失效、4 停止。origin：0 未映射、1 余弦振荡原点、2 同侧屈髋峰事件。mapping_reason：0 无映射、1 首次事件、2 事件刷新、3 缺历史、4 过期。reasons/reset_reason bit0..7：输入故障、过期、样本签名冲突、间隔异常、代次变化、数值异常、没有运动、拟合不足。

window_flags bit0..4：窗口含无效、初始化/获取代次变化、事件映射刷新、停止、控制 sequence/坐标代次不连续。窗口从上次采样打包后开始，计数在 100 Hz collect 中累积，饱和于 65535。事件字段是本帧最近映射来源；多次更新用计数表明，不能当成窗口内全部事件日志。

## 缺失与图形语义

全部页收齐并验证后才发布该侧辅助数据；缺一页即该侧缺失。相同重复页幂等，冲突页将该侧置空且保留 tombstone；不以之后相同页恢复。左右控制窗口、输出毫秒与主样本、已有主 trace 的控制 sequence/坐标 epoch/精确微秒必须一致；矛盾时整对辅助帧失效。8 个近期主样本、16 个侧页集合有界保存；更迟的页不回填旧帧。旧录制没有辅助字段时显示未记录。

第五类相位只用 reference_valid + reference_phase_01。原振荡相位单独在详情显示。事件对齐不是已验证的 A 时间相位映射，当前 time_mapping_validated=false，不能把同源 A/B/AFO 当作三票独立置信度。频率、重建及残差可以显示在获取/拟合不足期间的可用振荡状态；详情同时显示生命周期和有效性。变化率只用频率变化率有效位，初始化没有导数。

缺页、无效参考、获取代次/源代次/位置代次变化、源时间重复/回退/过大间隔、主采样缺口及窗口无效/初始化/停止都断线；第五相位还在事件映射刷新时断线。相位跨 100→0 时断线。没有插值补缺、跨样本借值或辅助接管主参考。

## 资源与传输预算

控制任务有界采集，无周期 heap 分配。START 首次选择扩展时分配独立 8 槽辅助队列：4864 字节（不含 allocator 元数据），以后复用。主 32 槽队列每槽仍 1640 字节；辅助槽按 stream+sample 精确匹配，覆盖后旧样本只能缺失，不会读到较新辅助状态。BLE 单消费者复制到独立 consumer scratch 后再发送，控制任务不会改写正在发送的缓冲。

波形、A/B、核心估计/许可、主动态状态先发，再发原主 trace，最后发辅助页。所有详情共享原有期限：10 Hz 为源样本后 90 ms，5 Hz 为 190 ms。辅助缺页计入 detail incomplete，不把已交付波形计为丢失；不放宽期限占用下一个波形窗口。每采样额外 48×20=960 字节（10 Hz 为 9.6 kB/s）；连同最多 114 页主 trace 和 12 个优先包，约 34.8 kB/s characteristic payload，未计 BLE 开销。MTU、批量包、主机调度和连接质量会影响完整率；MTU23 尤其容易缺页，缺失必须原样呈现。

本协议是 5/10 Hz 同步采样加 100 Hz 窗口摘要，不是完整保存每个 100 Hz 控制周期。实机 BLE 完整率、运行堆余量、栈高水位和 WCET 需要后续纯观测验证。
