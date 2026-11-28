# E-BGPO 阶段 1：现有代码审计

审计日期：2026-11-25。对象为当前工作区（工程版本 0.11.38），不是干净的 Git HEAD，也不是声称当前设备已运行本次审计源码。工作区已有大量固件及网页改动，本阶段不改任何运行代码，不烧录、不启动电机。

## 结论：图一基本正确，但只适用于当前产品行走路径

当前 `CONFIG_EXO_ADAPTIVE_ASSIST_MODE=y`。正式行走路径使用共享 `HIP_EVENT_TBE` 估计作为最终相位；AFO 与 acos 几何相位仍计算，但其融合结果随后被共享相位覆盖。共享相位无效时关闭相应输出资格，不回退到 AFO。

```mermaid
flowchart TD
    CAN[RS01 type 2 / 24 反馈] --> HIP[hip_joint：连续角、方向、零位、deg与deg/s]
    HIP --> SNAP[同一控制周期 sensor_snapshot]
    SNAP --> TBE[共享 gait_estimator：角差分、极值、周期、时间外推]
    SNAP --> AFO[exo_afo：三谐波自适应振荡器]
    SNAP --> ACOS[walking_event：幅值归一化 + acos + 趋势选半周期]
    AFO --> BLEND[内部有限幅融合]
    ACOS --> BLEND
    BLEND -.先赋值.-> PHASE[corrected_phase]
    TBE -->|产品分支最终覆盖| PHASE
    PHASE --> PROFILE[周期双高斯曲线]
    PROFILE --> GUARD[渐入、运动与方向门控、限速率、限功率、安全输出门]
    GUARD --> COMMAND[唯一关节命令发送出口]
```

证据：

- `main/exo_control_loop.c:492–518`：snapshot → gait → runtime，与助力/遥测共用同一快照。
- `main/exo_adaptive_runtime.c:171–187`：传入共享相位并校验来源序号、时间、epoch、相位原点。
- `main/exo_adaptive.c:242–250`：先取事件相位，再加入 AFO 的有限幅 50% 修正。
- `main/exo_adaptive.c:316–365`：walking + gait_reference_provided 分支覆盖 `corrected_phase` 与有效性。
- `main/exo_adaptive.c:396`：双高斯曲线实际读取最终 `corrected_phase`。
- `main/exo_assist.c:280`：读取当周期 runtime 建议；后续 controller/system 负责唯一输出。

图中的“先赋值”是**每次更新中的执行顺序**，不是仅上电初始化一次。历史台架/试验入口没有共享参考时行为不同，不能将图推广到所有模式。曲线后仍有多层门控和限幅，双高斯值不等于实际发送力矩。

## 输入来源、单位、时钟

| 输入 | 实际来源 | 核对结果 |
|---|---|---|
| `joint_sample.position_deg` | RS01 连续输出轴角 → hip_joint | `direction*(motor_deg-zero_deg)`，屈髋为正 |
| `joint_sample.velocity_deg_s` | 同一运动反馈中的速度字段 → hip_joint | `direction*rad_s*180/pi`，没有再除减速比；新层不可重复换向/换单位 |
| `position_velocity_deg_s` | snapshot builder 的独立抗噪位置速度估计 | 0.11.38 遥测使用此值；不是原始电机速度，也不是本次指定的相邻样本差分 |
| `source_timestamp_us` | RS01 `update_feedback()` 中 `esp_timer_get_time()` | 主控接收处理时间，**不是已验证的电机硬件采样时刻** |
| `source_feedback_count` | 同一临界区更新的反馈计数 | 位置、速度、时间、计数是同一完整反馈快照 |
| `captured_us` | 控制任务复制左右 hip 快照之后取时钟 | 表示控制快照采集时刻，不能替代每侧源时间 |
| `position_epoch` | 驱动连续位置坐标代次 | 与零位来源共同决定坐标有效性 |
| `reset_epoch` | snapshot builder | 坐标变化、源回退、采集时钟异常边沿触发；不是每次缺数据自增 |

位置和速度变换见 `main/hip_joint.c:110–122`；源完整性/有效性见 `:253–298`；驱动发布见 `main/rs01_driver.c:688–717`；反馈字段解码见 `:1649–1688`。

同帧证明的是软件来源一致，不证明两个物理测量具有相同延迟。差分有效时刻应标成相邻源时间中点；原始电机速度内部延迟目前未知，不能通过同帧关系直接宣称已时间对齐。

当前静态映射 LEFT=B/0x20、RIGHT=A/0x10。运行期方向和零位以 hip_joint 已验证的配置为准，不以静态历史正负号代替当前标定。

## 真实频率与去重

`main/exo_config.c:102–105` 配置为 **100 Hz 控制、10 ms 主动反馈、100 ms 电机在线超时**，快照/步态有效性更严格，使用 50 ms。`sdkconfig` 的 FreeRTOS tick 为 1000 Hz；它不是控制频率。

AFO 内部的最大 2 ms 数值积分子步也不是 500 Hz 新编码器采样。新层必须支持 2 ms 调用、10 ms 新源反馈的测试，但本次不擅自更改整个系统调度频率。

- `gait_estimator.update_side()` 按源时间不递增跳过滤波，差分使用实际 dt；`filter_alpha=.25 @100Hz` 转成 tau=30 ms，再用 dt/(tau+dt)。
- 它保存 `last_source_feedback_count`，但该函数**没有同时检查计数是否递增**。builder 能检查计数回退；“同计数但时间增大”的异常组合仍需新层显式防护。
- 全局快照序号/时间停滞或回退以及 reset_epoch 变化复位旧估计器；一侧普通无效只清该侧历史。共享坐标 reset_epoch 变化则清双侧，不可在新层无意绕过。
- 旧 TBE 在重复但尚新鲜的源反馈期间仍按 captured_us 外推相位；这是时间预测。新几何观测只能保留原 source timestamp 和年龄，不能将缓存重读标成新观测。

## 旧事件路径及零点问题

`gait_estimator.c:update_side()` 保留了角差分因果滤波、速度方向滞环、活动幅值、反转幅度、最小事件间隔、原角度极值时刻、反弹拒绝与超时。当前极值时刻是采样点，没有三点抛物线精化，也没有独立的确认时间字段。

现有细节与新要求的差异：

1. 当前 **屈髋—屈髋和伸髋—伸髋两个间隔都更新 period_s**，屈髋间隔才增加锁定周期计数。新层的正式周期需单独用可信同侧屈髋间隔；不能直接复用旧 period_s 冒充相同定义。
2. 当前最大屈髋保存为 `last_origin_us`；`side_phase()` 使用 `(now-last_origin_us)/output_period_s`。输出周期在锚点冻结，90% 后用单调指数尾部，事件缺失不会自由运行跨周期。
3. `initialize_output()` 却把 `phase_origin` 设为 `INITIAL_CONTACT_ESTIMATE`，并置 `CONTACT_INFERRED`。没有独立触地检测或从髋峰到触地的已标定转换。因此这是**数值锚点与语义标记不一致**，不是已有真实 HS 相位。
4. 不能直接把旧输出枚举改为 HIP_FLEXION_PEAK：runtime 当前明确只接受 origin=3，测试也验证其他原点被拒绝；会影响产品输出。应在新结构中明确 origin=HIP_FLEXION_PEAK，旧接口冻结。
5. 当前 confidence 主要是周期预测误差与等待事件质量；全局另有双侧周期/相位距离降权。它不是附件要求的分解事件/速度/相图评分，也不是事件校准许可。
6. 现有对侧一致性比较当前两侧相位，尚无“回到本侧事件 te 的对侧运动学特征”。不能把它当成新的对侧事件验证器。

## AFO、acos、IMU 与曲线边界

- `exo_afo.c`：三谐波模型，phase/omega/振幅更新，保留原样。
- `exo_adaptive_event.c:92`：当前几何参考是 acos，一维角幅值与方向选分支，隐含最大伸髋=50%；尚无独立二维 atan2 相图、训练轨迹距离、LUT、自交检查或历史事件回溯校准。
- 旧台架 `exo_adaptive_event_update()` 使用 omega×确认延迟补偿；新层应回溯历史相位，不能照搬当作变速已验证方法。
- `exo_attitude.c/.h`：独立板载姿态滤波器，包含校准、四元数及可选磁航向，不进入共享 gait snapshot 的相位输入。本次不动它，也不使用腰 IMU 判断第一层有效性。
- 项目没有独立 `exo_afo.h`/`exo_adaptive_event.h`；相关类型和声明集中在 `main/include/exo_adaptive.h`，不是缺失实现。
- `exo_adaptive_config.c` 产品预置为伸髋峰 .10、屈髋峰 .60（以旧 IC 语义命名）；历史 walking 预置 .25/.75。不要按截图或旧注释重新设置任何助力峰值。
- `exo_adaptive_profile.c` 为周期 von Mises 形式双高斯。新算法输出独立结构，禁止写入 `corrected_phase`、改变此曲线、力矩及安全逻辑。

## 已执行的基线验证

使用本地 Zig C 编译器，实际链接当前 C 源码；不访问硬件。16 个程序构建/运行通过，其中 14 个当前实现程序、2 个历史对照程序；这是测试程序数量，不是声称新增 16 项 E-BGPO 测试。

| 入口 | 结果 |
|---|---|
| `gait_stage1_regression.py` | phase9（8/8）、telemetry、phase integration、历史/当前 metrics，共 5 个程序通过 |
| `latency_regression.py` | telemetry latency、reversal recovery、当前/历史 boundary，共 4 个程序通过 |
| `afo_native_regression.py` 指定用例 | shared_authority、bilateral_recovery、standard、core、fault、observer、continuity，共 7 个程序通过 |

关键证据：shared_authority 对不同置信度/旧内部事件状态检查最终命令相等；standard 检查最终相位与共享相位一致且来源失配关闭；180 秒变速边界用例有效覆盖 17600/17600，并验证缺峰/过期失效。

已有合成测试中，当前 TBE 稳态 1 Hz 圆周 MAE=0.366 个百分点，持续加速用例=6.947 个百分点。该差异说明应专门检验变速，但**不证明 E-BGPO 已更好**；这不是人体数据精度或实时性验收。

命令、输出与数值：`output/e-bgpo/audit/{native,gait,latency}/`。本阶段没有新 E-BGPO C 代码，不能宣称其 25 类测试通过或 ESP32 计算预算已达标。

## 审计后的实现约束

旧 TBE、AFO、曲线、原点枚举、BLE 和安全链都作为冻结基线。第一层以相同 snapshot 并行更新，独立导出观测；默认仍为 LEGACY_EVENT_TBE。EVENT_PORTRAIT 表示独立观测算法选择，不赋予电机控制权；SHADOW 只增加计算与记录。

实现顺序及数据门槛见 [E_BGPO_implementation_plan.md](E_BGPO_implementation_plan.md)。阶段 1 完成后才建立阶段 2 离线处理。用户已确认暂时没有本机逐帧双速度静止/行走数据，需后续采集，不能填造相关阈值。
