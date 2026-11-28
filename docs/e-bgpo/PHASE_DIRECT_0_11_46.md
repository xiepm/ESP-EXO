# 0.11.46 相位直通测试版

## 本次记录与无助力证据

输入 `/home/xpm/Downloads/exo-walk-2026-11-28T12-04-10.513Z-7abea5b2.csv`，SHA256 `5945027459315f7dd8a1198320221e99fedb47bba85cc6d99acf60422e5e6e44`。

327 帧、32.61 秒；全部 systemState=ACTIVE、outputAllowed=true、realOutputEnabled=false，双侧助力建议及应用力矩均为 0；327 帧 unavailableReason 均为 AFO_REARM_REQUIRED。

69 个完整单侧追溯中，37 帧相位层已经许可，仍被硬故障锁存拦截（当前 fault 为 REARM 或 REARM|PHASE）。因此相位置信度/许可不是整段零输出的唯一原因。记录从设备时间 79.621 秒开始；首次故障字段为空，不能由这份低频 CSV 反推首次故障子类型。

用户接上 USB 后读取 `system_status`、`afo_trace 0`、`adaptive_status`、`control_status`、`body_record status`。串口打开/读取时收到 USB_UART_CHIP_RESET 和启动日志，设备已开始新 boot（2736144838），旧首次故障记录未能取得。未发 START、STOP、配置或烧录命令；当前旧固件 0.11.45 为 IDLE。这一限制不能被描述为已查明或已修复首次硬故障触发源。

## 控制行为

新增 Kconfig `EXO_PHASE_DIRECT_REFERENCE`，依赖主相位估计器控制，本测试版开启；关闭可恢复原相位门控策略。

- 在同一快照、同一坐标代次、有效新鲜输入和有限相位/频率条件下，最终参考直接等于内部估计；不再由估计器 valid、ACQUIRING、CYCLE_WAIT、ANCHOR_SETTLE 或软超时状态清空最终参考。原估计器内部的状态、置信度、事件更新和诊断保持原值。
- 相位层不再要求 MOVING 或新的 START 后锚点；在助力消费者中同步旁路重复的运动状态/START 后锚点要求，避免只改显示。
- 相位质量仍显示，力矩质量阶段增益为 1，不参与力矩缩放。估计器的观测融合没有改动。
- 未 START、急停、反馈无效/超过 50ms、序号/坐标/时间不匹配、缺少有限相位/频率仍禁止。运动幅度、位置速度观测、方向、角度/速度窗口、功率、力矩上限、渐入和 slew 均保留。
- 硬输入/时钟/配置故障锁存仍需排除原因后 STOP/START，不会因为相位门控旁路而强制清锁。新启动后的恢复在完整离线命令链中验证。
- 追溯 schema 3 flags bit9 表示相位门控已旁路；网页显示“已旁路（测试）”，同时保留输入/START/急停等阻止原因。旧版本追溯按原语义读取。新固件版本在网页能力白名单中显式支持。

## 验证

- ESP-IDF 固件构建成功，应用 827648 字节，分区余量 21%；产物的 sdkconfig 确认直通模式开启。
- 18 组相位/观测回归通过，含原门控策略回归与新直通测试；23 组助力回归通过。
- 新直通测试穿过实际 phase_control → gait → adaptive/runtime → assist → controller/composer，末端 CAN 为主机桩。零质量、ACQUIRING、等待事件、旧锚点的情况下，600 tick 评价窗口左右各 360 个非零最终指令；注入硬输入故障后清零且保持锁存，STOP/START 后左右各 540 个非零最终指令；3880 次模板检查证实使用内部相位且质量增益为 1，力矩不超 0.5 N·m 测试上限。
- 实测记录边界检查：69 个完整单侧帧，原最终参考 40 帧、原相位许可 37 帧；新直通保留 58 帧有效数值，逐值完全一致。仅重放记录中的 estimator→control 边界，没有插值 100Hz 编码器样本，也没有声称重放了真实力矩或消除了历史硬锁存。
- 网页生产构建、TypeScript、344 项测试通过，覆盖版本能力、曲线配置、追溯解析、存储与回放。

证据目录：`output/phase-direct-20261128/`；固件包：`firmware/0.11.46/`。已完成烧录及静止读回验证，未在人体上验证助力效果。烧录重启后曲线 RAM 配置需要网页重新保存并读回，再由操作者启动测试。

## 烧录与读回

预检设备为 IDLE、Run requested=no、Output allowed=no。向已连接 84:c7:bb:4a:90:e8 写入启动程序、分区表、应用，三段均通过 esptool 哈希校验；未擦除 NVS。

读回版本 0.11.46，ELF SHA256 `2be4ed92064f68003b9e2d1e52f77ee23a564108a075754b82122d3c7ee887b9`，与固件包完全一致。设备 IDLE、Ready to start=YES、START requests=0、Output allowed=no。启动后检查控制循环 100Hz，无 deadline miss、skip、output error；BLE host synced，等待用户重新连接。

证据：`preflash-status.txt`、`flash.log`、`postflash.json`。未执行 START 或配置曲线；用户需刷新网页、重连并保存/读回曲线后开始实际测试。此验证没有证明实测首次硬故障触发源已消除。

本地生产控制台已在 `http://127.0.0.1:4174/exo` 重启并核对实际提供的 JS 包包含 0.11.46 兼容代码；用户刷新后生效。证据：`web-served.json`。
