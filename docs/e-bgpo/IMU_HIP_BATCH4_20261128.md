# 第四批：腰部九轴与髋部同步记录（2026-11-28）

本批完成软件采集、逐帧记录、审计和离线动作标定工具。照片确认安装于后腰横梁附近；用户明确“先完成软件，轴向稍后通过动作标定”。因此**原始数据始终标记安装未确认，没有将图片方向写成芯片轴向，没有生成已标定腰部姿态**。真实安装标定和本机完整记录验收尚待后续观测会话。

## 实现范围

- `main/exo_sensors.c/.h` 给 QMI8658A 六轴、QMC5883P 三轴分别增加读事务起点和源代次，保留原始计数、原始值、物理量、完成时间及错误状态。初始化/重试增加代次，累计样本计数不清零。
- `main/exo_attitude.c/.h` 输出既有融合/标定的代次，以及既有陀螺偏置、磁偏置、比例、软铁矩阵和磁轴映射；本批未改变姿态算法。既有四元数是 QMI 板坐标到世界坐标，不能改称已标定人体姿态；磁航向是否参与以字段标志为准。
- `main/exo_body_record.c` 在采样任务发布九轴/姿态快照。在原控制周期完成输出后，按**该周期原始捕获时间**选择此前最近的 IMU 发布快照。两槽历史没有可用因果样本时记缺失，不使用未来测量。独立 32 槽诊断环形缓存，100 Hz 控制周期采集，默认关闭。
- 主估计器、辅助 AFO 以 sequence、坐标 epoch 和输出时间严格匹配当前控制帧。包内保留左右髋源时间、计数、位置代次、角度、速度、转矩，A/B/内部/最终/AFO 五类相位、主许可与失效原因、事件时间和 AFO 动态指标。主/辅身份不符时留下空值，绝不拼接邻帧。
- `main/exo_body_console.inc` 提供独立 `body_record` USB 诊断协议。`tools/imu_body_record.py` 提供采集、CRC 检查、无补点 JSONL/CSV 导出、时效/漏帧审计、动作标定及离线应用。旧 BLE 0x27 板载信息页仍是分时快照，不冒充本协议的同步帧；本批没有改网页或旧记录格式。
- 本模块没有主估计器反馈、助力否决或运动识别输出；对传感器、主链路和辅助 AFO 只读。stop 只冻结记录，重新 start 仅建立新记录 session，不重置估计器或姿态。

## 时间和有效性契约

所有固件时间来自 ESP 单调微秒时钟；boot_id + session + record_id 标识记录，源 epoch + count + source_us 标识传感样本。64 位时间和事件 ID 导出为十进制字符串，避免 JavaScript 2^53 精度损失。

QMI/QMC 时间是主控读取完成时间，`read_begin_us` 是状态寄存器读取之前的时间，**不是芯片实际转换时间**。QMI 以 224.2 Hz ODR、现有 100 Hz 主控轮询抽取，QMC 独立采样。本批实现可审计的统一主控时钟关联，未实现硬件同步触发或芯片时钟漂移估计。

- 发布快照必须在控制捕获前，且不超过 250 ms。
- 六轴需 bus/config/valid、非零源代次、有限值、合法读事务区间，样本不晚于发布，且年龄 ≤50 ms。
- 磁力计同类检查，年龄 ≤100 ms；两者均有效且读取完成时间差 ≤20 ms 才置 `nine_axis_host_skew`。该位仅表示主机时间偏差界限。
- 姿态还需有效、完成陀螺标定、未锁定原始模式、四元数模长合格，且姿态时间与本帧六轴源时间一致。
- 重复源样本可随多个控制帧保留，`new_qmi/new_mag` 区分重复；标定按源 count 去重，不把控制帧数当独立 IMU 测量数。
- 缺失浮点量使用 NaN，JSON 为 null。失效原始传感值可以保留供追溯，消费者必须使用有效位。无插值、外推、补线或助力接管。
- 环形缓存记录 overwritten 累计覆盖次数；它不是主机实际丢帧数，主机通过 record_id 缺口判断实际漏收。约 320 ms 的缓存不能保证慢速 USB 客户端无丢帧。

## USB wire v1

命令仅为 `body_record start`、`stop`、`status`、`<session>:<cursor>`。start 幂等；stop 后可继续读取已冻结的尾部；每次最多返回 24 帧，固定请求上界。错误返回 BODYERROR。尚无内存或分配失败时不改变控制状态。

```text
BODYMETA,1,boot_id,app_version,elf_sha256,session,192,32,enabled,oldest,latest,overwritten
BODY,1,session,id,1536个十六进制字符,CRC32
BODYEND,1,session,cursor,upper,emitted,overwritten
```

包为 192 个显式 little-endian uint32 word（768 字节），float 为 IEEE754 单精度位表示，u64 为 low/high 两个 word。CRC32 为标准 reflected 0xedb88320，覆盖 768 字节。CRC 校验、包内/外身份或 metadata 不符的帧被拒绝；重复相同帧去重，冲突帧报错。原始 raw.log 和逐帧 wire_hex 都保留。

| word 范围 | 内容 |
|---|---|
| 0–10 | schema/session/id、控制 sequence/epoch/us、IMU 发布时间、有效标志、覆盖数 |
| 11–24 | 两芯片的源时间、读事务起点、样本计数、源代次、错误数 |
| 25–35 | 姿态标定代次、更新/不连续计数、标志、姿态/磁时间、标定进度及拒绝信息 |
| 36–51 | 原始物理量：加速度 g、角速度 deg/s、磁场 μT；板坐标四元数 wxyz、陀螺偏置 |
| 52–69 | 磁标定偏置、比例、3×3 矩阵和有符号轴映射 |
| 70–78 | QMI 6 个、QMC 3 个原始整数 |
| 80–92 | 静态窗口标准差、重力变化、芯片状态、超时/溢出；79、87、93–95 保留 |
| 96–143、144–191 | 左右各 48 word：髋输入、事件、四类主相位、许可和主状态、独立 AFO 参考及动态诊断 |

word9 位值：1 六轴有效，2 磁有效，4 姿态有效，8 九轴主机偏差合格，16 主链路同帧，32 AFO 同帧，64 新 QMI，128 新 QMC。完整字段、单位和各子标志对应见 `tools/imu_body_record.py:decode`，与 `exo_body_record_pack` 的 C fixture 交叉验证。AFO 原始振荡相位与事件对齐参考分开保存；`time_mapping_validated` 未因本批改为真。

## 后续实际采集与动作标定

当前设备没有本批协议，以下步骤供以后获准更新固件后执行；本次未执行烧录或动作采集。工具依赖本项目 `.venv` 的 numpy、pyserial。

```bash
.venv/bin/python tools/imu_body_record.py capture --port /dev/ttyACM0 --seconds 30 output/waist-session-01
.venv/bin/python tools/imu_body_record.py decode output/waist-session-01/raw.log output/waist-session-01-decoded
.venv/bin/python tools/imu_body_record.py calibrate output/waist-session-01/frames.jsonl annotations.json output/mount-candidate.json
.venv/bin/python tools/imu_body_record.py apply output/waist-session-01/frames.jsonl output/mount-candidate.json output/waist-body.jsonl
```

`--port` 必须替换为实际 ESP32 USB JTAG 设备路径。capture 只发送 system_status 和 body_record 白名单命令，先确认 Run requested=no、Output allowed=no，拒绝覆盖已在运行的记录。读取旧固件或协议不支持时中止。DTR/RTS 预设关闭，不调用复位、烧录、助力 START。操作系统/USB 开口仍可能伴随设备复位，工具在记录中发现 ROM/reset banner 时中止并保留原始日志；离线解码在复位后要求新的 metadata。

记录后从 frames.jsonl 的源微秒时间人工选取互不重叠的动作区间（示例数字需替换）：

```json
[
  {"label":"stationary_upright","from_us":"10000000","to_us":"13000000"},
  {"label":"forward_tilt","from_us":"15000000","to_us":"16000000"},
  {"label":"left_turn","from_us":"20000000","to_us":"21000000"}
]
```

动作安排：直立静止至少 3 s；单独向前倾，标注前倾段而非往返全段；恢复直立后，单独向左转，作为独立方向验证。回位和混合动作不包含在标定区间。标注源必须是实际动作，不允许按算法输出反推标签。

拟合规则：静止重力给出 +Z 上，均值估计陀螺偏置；前倾陀螺运动轴投影到重力正交平面，得到 +Y 左；叉乘得到 +X 前，构成右手 FLU 旋转。左转段验证 +Z 转向及交叉轴串扰。静止要求 ≥2 s、≥100 个不同样本、gyro std≤1.5 deg/s、accel std≤0.03 g、重力模长 0.85–1.15 g；动作需 ≥30 样本、有效轴均值 ≥5 deg/s、串扰 ≤35%。时间倒退、>50 ms 缺口、区间截断、非有限值、同身份冲突和跨 boot/session/源/标定代次拒绝。

输出是带内容 hash、数据 SHA256、源身份、区间和验证量的 **offline_motion_calibration_candidate**。`apply` 仅允许同一精确记录和有效右手矩阵，另增 `body_derived` 加速度/去偏置角速度，保留全部原始值与缺口。它不写入固件，不转移到其他会话，不宣称单姿态已完成加速度零偏/尺度、磁场硬软铁或绝对航向标定。磁力计历史标定和板坐标姿态仍独立记录；腰部磁矢量、人体姿态字段保持空，不冒用旧安装映射。

## 验证及资源

命令和全部日志在 `output/imu-batch4-20261128/`：

- `python3 tools/motion_observation_regression.py output/imu-batch4-20261128/regression`：既有 15 组 C 回归全部通过，实际算法模块、严格告警和 UBSan。
- `python3 tools/imu_body_regression.py`：新增 C wire/CRC/时效/未来样本/失效/重复/覆盖/会话测试；9 项 Python 解码、标定、轴向符号、坏数据拒绝、应用溯源测试；既有板载姿态测试全部通过。
- 同输入 4000 帧，辅助 AFO 在两次运行均启用，仅切换 body recorder。A/B、内部估计和有效性、最终参考及许可、旧 adaptive 输出逐字节一致，执行器五元命令逐字段一致。每路包含 2235 个非零模拟侧命令；含源故障、重复输入、时间异常、停顿/恢复、坐标改变。真实硬件未启用输出。
- ESP-IDF v5.5 编译通过，复用第二批的隔离 sdkconfig，不改根 sdkconfig。固件 `output/imu-batch4-20261128/firmware/twai_network_master.bin`，824224 字节，比第二批 +5088；SHA256 `dac598af76053f8e7d1a68dcb2e452bef1195c0b9ee4f0e00352a4e47acc30ce`。本地版本仍 0.11.42，用构建目录/完整 hash 区分不同批次。
- 目标 ABI `sizeof`：记录堆块 28720 字节（首次 start 分配，以后复用）；控制台读包临时堆约 2308 字节；包 768、源快照 408 字节。控制/采样任务无新增堆分配或串口输出。静态 BSS 比第二批 +40 字节，data +16 字节。链接报告 DIRAM 余量 653 字节，**不是运行时可用堆统计**；不能继续随意加静态缓存。分配失败仅报告诊断错误。
- 编译器单函数栈帧：控制任务仍 3152 字节，采样任务 480，capture 48，pack 112，控制台命令 272；任务既有栈配置不变。不是完整调用树上界或实机高水位。
- 主机 pack 200000 次平均约 0.091 μs（本次运行）；不代表 ESP32 WCET。USB ASCII 约 156 kB/s@100Hz，加协议开销；实际 USB 吞吐、漏帧率、堆余量、栈高水位和控制期限还需本批固件的纯观测实测。记录可如实揭示缺口，不能保证所有主机无损。

## 代码、构建产物与设备实际状态

本批代码已经写入工作区，本批验证固件已经构建；**没有烧录到设备**。设备只读查询记录在 `device-readonly.json`：实际 0.11.41（Nov27 15:49:13），QMI 0x6b/id05、QMC 0x2c/id80 均被读到 configured/valid；查询时输出关闭、未请求运行。查询日志出现 USB_UART_CHIP_RESET 启动原因，不能把这次连接描述成已证明无复位。没有发出助力启动、烧录或显式复位命令。

这只能验证旧固件下传感器可读，不能替代本批固件的同帧录制、真实轴向和动作标定验证。没有真实标定数据时，标定候选文件不预先伪造。

## 第五批接续

1. 后续获准更新设备固件后，首先完成无助力记录吞吐/时效、内存/任务时限验收，再按以上三动作采集并人工复核安装标定；安装固定性变化需新记录/新候选。
2. 为上/下楼、上/下坡、左右/掉头、蹲下、正常/快速步行、启停和异常采集独立标签。同步记录提供源身份，不能用接口存在代替识别完成。
3. 第三层按地形、转向、姿态、节奏分量管理，允许未知；先离线验证各分量及组合，再讨论在线消费和有界 AFO 更新。原独立助力许可不因新增 IMU 失效而增加否决。

## 同日网页接续

用户随后要求连续查看 IMU 并与髋角、五类相位一起记录/回放。该网页接入已另批完成：实时数据页新增 USB 同步波形、IndexedDB 保存、CSV/JSONL 导出导入和逐帧回放。详见 [网页接续报告](IMU_HIP_WEB_20261128.md)。本报告上文“本批没有改网页”指先前固件/命令行软件批次的范围；当前网页已有接续实现。实机固件及安装标定待办不变。
