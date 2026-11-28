# E-BGPO 输入数据字典与证据边界

2026-11-25，阶段 2 预检查。本文只确认已存在的输入；未来 C 状态/输出结构尚未实现，不代表完整接口验收。

## 本机在线输入

| 字段 | 单位/定义 | 使用要求 |
|---|---|---|
| `joint_sample.position_deg` | deg，屈髋为正，已扣中立位 | 直接使用，不重复换向/减零位 |
| `joint_sample.velocity_deg_s` | deg/s，驱动报告速度，已经换向 | 保留为独立电机通道，不再乘减速比 |
| `source_timestamp_us` | us，主控处理该反馈的单调时钟 | 不宣称硬件采样时刻；台架核查延迟和接收抖动 |
| `source_feedback_count` | 累计反馈计数 | 与源时间共同检查重复/回退/不一致 |
| `position_epoch` | 连续电机坐标代次 | 不同代次的位置不可做差分 |
| `zero_source_*` | 标定所用源时间、计数、epoch | 坐标变化需清估计历史 |
| `captured_us` | us，左右反馈复制后的快照时间 | 用于年龄与缓存有效性，不代替源dt |
| `reset_epoch` | 快照坐标/源异常代次 | 严格保留当前复位语义 |
| `mapping_valid/direction_valid/zero_valid` | 坐标有效位 | 不通过则没有可用人体角输入 |
| `feedback_valid/online/joint_valid` | 源与关节有效位 | 与新鲜度、有限值及非未来时间同时检查 |
| `position_velocity_deg_s` | deg/s，0.11.38 抗噪位置估计 | 旧遥测用途；不可冒充独立电机速度 |

新差分通道定义为 `(q[k]-q[k-1])/actual_dt`，有效时刻为两点源时间中点。RMS/P95只对经过对齐检查的残差计算。没有足够数据时质量状态为不可用，数值零不能代表已测得零噪声。

## 公开数据

来源：[Dryad 原始发布](https://datadryad.org/dataset/doi:10.5061/dryad.8kprr4xsv)，[Zenodo 镜像](https://zenodo.org/records/10849318)。DOI `10.5061/dryad.8kprr4xsv`，2024-03-21，AB01–AB34。作者元数据标为 CC0。

原始 README 与元数据已下载到 `output/e-bgpo/data/`。以下语义来自 README，而非根据字段名猜测。

| 文件/字段 | 作者定义 | 本项目处理 |
|---|---|---|
| `exo.csv/time` | s，与动捕时间对齐，可负数 | 保留原值；若回放接口必须正时间，整试次加同一已记录偏移，不删负时刻 |
| `enc_angle_l/r` | rad，伸髋正 | 离线适配为 `-angle*180/pi`，仅在适配层转换一次 |
| `enc_velo_l/r` | rad/s，编码器位置后向差分后，因果2阶10Hz Butterworth低通 | 命名 dataset_filtered_difference；**不是 RS01 motor_reported** |
| `gp.csv/gp_hs_l/r` | [0,1]，以HS分段的离线步态相位 | 只供离线参考转换和评价；绝不传入在线估计 |
| `gp_to_l/r` | [0,1]，以TO分段的离线相位 | 本次不用作屈髋零点 |
| `angle.csv/hip_angle_l/r` | 动捕逆运动学角，离线零相位6Hz滤波 | 不能用作实时编码器输入；必要时只作离线参考分析 |
| IMU/torque/moment | 其他传感与生物力学字段 | 不进入本次第一层算法 |

所有文件名相同试次的 time 应一一核对，不能仅按行号拼接。原数据网格200Hz，但 AB01–AB09 有上采样：原采集循环5–20ms的段未必被标NaN，超过20ms的段会NaN；因此不能把每个5ms行宣称为原始新反馈。其余25人没有README所述的该采集问题，但仍无本机源计数/position_epoch。

HS标签有时来自力平台，有时根据脚跟标记点速度推断。字段本身没有逐标签可信来源位，不能统一声称实测脚触地。NaN和未完整覆盖周期均须显式屏蔽；相位可用率不是几何观测有效覆盖率。

## 来源不可替代

| 验证目标 | 公开数据是否足够 |
|---|---|
| 双侧编码器相图、跨被试单调映射 | 可以开展；需另核查有效区间、自交与参考端点 |
| 现有TBE相对于HS转屈髋参考 | 可以离线评价；须注明参考相关性及重采样限制 |
| 简单差分 vs 数据集已滤波差分 | 可以比较，结果只适用于这两种处理 |
| RS01独立电机速度 vs 差分 | **不够：没有独立电机速度** |
| RS01静止噪声、源时间延迟、计数一致性 | **不够：需要本机原始逐帧记录** |
| ESP32-S3 P50/P95/P99/栈预算 | **不够：需要目标板测量** |

用户已确认本机所需逐帧数据暂无。该限制不会被虚构速度、人工source count或模拟的ESP32耗时代替。

## 后续观测接口约定

相位均为cycle，[0,1)仅用于对外展示；有符号分歧/误差在[-.5,.5)。最大屈髋为0，伸髋无固定相位，IC_ESTIMATE与HS_REFERENCE不混用。时间为us，周期为s，角度deg，速度deg/s，内部atan2为rad。

观测必须额外携带source timestamp/count、epoch、年龄、new_sample，以及candidate/confirmed/accepted/used_for_calibration四个独立事件状态。保留附件要求的原始/映射/最终几何相位、两路速度、子评分、事件te/tc、target/applied offset及拒绝原因。待C接口落地后逐字段补充真实结构与布局，不把本文的规划写成已实现ABI。


## 本轮新增文件与来源标签

- `tools/geometry_native_bridge.c`：真实C回放输出19列（每时间点、每侧）：raw phase、mapped phase、corrected phase、event phase、radius、target/applied offset、quality、event kind、actual te、accepted、used_for_calibration、reversal、signed disagreement、flags、period、confirmation delay、contra quality、effective velocity time。相位cycle；时间s；角度deg。无效连续相位在主机表中为NaN，固件结构使用独立有效位。
- `source_timestamp_us/count/epoch` 属于输入帧证据；`velocity_effective_timestamp_us` 是角度差分中点或校准对齐后的有效时刻。不能混作控制任务调用时间。
- `event.candidate/confirmed/accepted/used_for_calibration` 分开保存。当前候选对外在极值确认时输出；完整候选生命周期/质量融合仍属于后续固件验收事项。
- 四种来源标签：`PUBLIC_DATA_STATISTIC` / `HARDWARE_BENCH_MEASURED` / `HUMAN_WEAR_VALIDATED` / `UNVALIDATED_INITIAL_ASSUMPTION`。硬件未知状态为 `PROVISIONAL_NOT_HARDWARE_CALIBRATED`，不是sigma=0或延迟=0。
- `trajectory_step_distance` 是周期固定101点的相邻步进距离；`trajectory_reference_distance` 是到训练LG参考曲线的最近距离，二者不可混用。参考曲线仅拟合训练被试。
