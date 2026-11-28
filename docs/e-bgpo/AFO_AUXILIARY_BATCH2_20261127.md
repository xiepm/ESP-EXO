# 第二批：辅助 AFO 波形、同帧记录与回放

2026-11-27。完成代码、主机验证和隔离固件构建；**未烧录，未连接设备，未启动实际助力**。工作区原有改动保留，没有 reset、checkout 或提交。本批开始时的文件副本及 git 状态在 `output/afo-batch2-20261127/before/`；本批独立差异和哈希见同目录 `batch2.patch`、`verification.json`。

## 完成内容

- 保留 A 时间相位、B 几何相位、内部估计、最终有效参考；增加第五类 **AFO 参考相位（辅助）**。只显示 `reference_valid` 对应的事件对齐相位，原振荡相位在独立详情中保留，不借用 adaptive corrected_phase 或主最终参考。
- 增加辅助频率、有效源 dt 上的频率变化率、角度重建、瞬时残差、残差 EMA RMS 波形。获取/拟合不足期间仍可查看可用的频率与重建诊断，但这不声明参考有效；变化率初始化时留空。
- 逐帧详情包含源/位置/获取代次、源计数、源/积分/输出时刻、有效性/时效/生命周期、两类相位原点、映射偏移、事件 ID/te/tc/代次/原因、残差窗口及谐波系数、辅助执行耗时。AFO `time_mapping_validated=false`，不提供与 A 的直接相位差，也没有增加主估计器反馈或助力否决。
- 100 Hz 主循环在只读快照的 sequence、坐标 epoch、output/captured 时间完全相同时采集；5/10 Hz 采样输出最新状态及采样间窗口的无效、初始化、停止、映射更新、控制断点摘要。不是完整的 100 Hz 原始控制日志。
- 新 capability、独立 type12 分包及 type13 预期标记，旧请求和原相位字段不变。详细布局与时序见 [wire v1](AFO_AUXILIARY_WIRE_V1.md)。不放宽原 BLE 详情截止时间。
- 记录写入现有 IndexedDB 样本键，迟到但仍在组装窗口内的完整辅助页更新同一帧；CSV、JSONL 导出和本地/文件回放保存完整 word 数据和缺失/冲突标志。旧记录仍可回放，无辅助字段即未记录，不生成替代值。
- 缺页、冲突、无效参考、源代次/获取代次变化、重复或异常源时间及窗口失效均断线；第五类相位在事件映射刷新和相位跨圈时断线。不补线、不沿用邻帧、不外推到控制时刻。

## 修改入口

| 范围 | 文件 |
|---|---|
| 辅助窗口采集/序列化 | `main/exo_afo_aux_trace.c`、`main/include/exo_afo_aux_trace.h`、`main/include/exo_afo_aux_wire.h` |
| 同帧读取/独立缓存/发送 | `main/exo_control_loop.c`、`main/exo_telemetry.c`、`main/exo_ble.c` |
| 请求兼容 | `main/exo_ble_protocol.c`、对应头文件、`web-bluetooth-console/lib/exo-ble-protocol.ts` |
| 解码/组装/保存/回放 | `web-bluetooth-console/lib/exo-afo-auxiliary.ts`、`exo-telemetry-stream.ts`、`exo-recording-playback.ts` |
| 波形/详情/协商 | `web-bluetooth-console/lib/exo-scope.ts`、`app/exo/telemetry-scope.tsx`、`afo-frame-details.tsx`、`phase-frame-details.tsx`、`page.tsx` |
| 验证 | `tools/afo_aux_trace_test.c`、`tools/test_afo_aux_browser.mjs`、`web-bluetooth-console/tests/exo-afo-auxiliary.test.mjs` |

AFO 内核、辅助 observer、现有主估计器、几何观测、相位控制和旧 adaptive 算法在本批没有修改；仅在主循环既有遥测出口读取辅助快照。

## 验证证据

1. **15 组 native C 回归通过**，实际模块编译，`-O2 -Wall -Wextra -Werror -pedantic` 和 UBSan。命令：`python3 tools/motion_observation_regression.py output/afo-batch2-20261127/native`。
   - 新增 5/10 Hz 辅助 opt-in 关闭/开启对照：相同采样输入下整个原遥测样本结构（仅消除 stream ID 和新增 expected 标记的预期差异）逐字节一致，含主 trace、有效位与许可。
   - 实际 packer/队列/wire 测试：源快照只读，超过 2^53 的事件 ID 完整，采样间短暂无效和映射刷新不丢，stream 重启、覆盖、缺失 sidecar 不串帧，旧 opt-in 兼容。
   - 原 4000 帧实际主链路双路回放继续通过：A/B、估计器、最终参考、许可、旧 adaptive 输出和五元命令一致，各有 2235 个模拟非零侧命令；辅助无效而主许可仍保持的侧帧 218，未授权助力时辅助仍有效的侧帧 924。包含源故障、重复样本、时间异常、停顿/恢复及坐标变化。全部为 host 模拟。
2. **网页生产构建 + 301 项测试通过**，包括 8 项新增辅助用例；TypeScript `--noEmit` 通过。系统 `/usr/bin/node` 不含 TS support，验证使用现有 Codex runtime 的 Node。
   - C 生成的真实 20-byte fixture → 协议解码 → 同帧组装 → CSV/JSONL → 回放；64-bit ID 和时间保真。
   - 缺页、乱序、相同/冲突重复、外来 stream、输出时间错误、主/辅控制帧身份不一致；冲突不因重传复活，左右不互相补值。
   - 移除全部辅助页后，原四类波形、主 trace/核心许可逐字段一致；辅助失效不遮掉有效主参考。
   - 源代次、初始化代次、重复积分时刻、窗口无效/映射刷新/停止、相位跨圈、32-bit 毫秒回绕；迟到详情持久保存、旧记录兼容。
3. **真实浏览器 UI（模拟 WebBluetooth）通过**：capability64→START bit11；五类波形同时存在；保存 IndexedDB 后刷新再打开；逐帧进入 AFO 失效帧时主参考仍为 25%；事件 ID/三个时间戳/EMA 窗口可见；桌面和 390 px 界面无水平页面溢出、无 JS 错误。截图及结果在 `output/afo-batch2-20261127/browser/`。没有访问实际蓝牙设备。
4. **ESP-IDF 固件构建通过**。使用第一批 sdkconfig 的隔离副本，输出 `output/afo-batch2-20261127/firmware/twai_network_master.bin`，819136 字节；SHA-256 `c20229b0fd3b59573e92a32d54c9469cd1f4afc2f9234a896fc9ab7fd1cade66`。相比第一批既有产物增加 2976 字节。保持 0.11.42 本地验证版本标识，以独立目录和哈希区分；**不能据此推断设备固件**。

## 资源与未验证部分

- 既有主遥测样本仍 1640 字节、32 槽不扩张。辅助 8 槽及 producer/consumer scratch 共 4864 字节，在首次辅助 START 分配一次，以后复用。分配失败时该 START 返回失败，保留先前流及控制状态，不改变助力许可。
- 目标构建静态 BSS 相比第一批增加 **568 字节**，其中辅助窗口状态为 552 字节；主状态结构布局/对齐和指针占其余增量。DRAM 布局已很紧，后续不能随意再加静态副本。
- control_task 编译器自身栈帧 2640→3152 字节，collect 64、pack 192 字节；任务配置仍 8192 字节。**不是**完整调用树上界或目标板栈高水位。
- 主机 1000000 次 collect + 每十次 pack 的平均 CPU 耗时约 0.015 μs/控制 tick，仅作主机实现开销记录，不能推算 ESP32-S3 WCET。原辅助 `execution_us` 字段测的是 observer 本身，不包括本批打包/传输。
- 每采样增加 960 字节辅助包；10 Hz 新增 9.6 kB/s payload。原波形/核心/主 trace 优先，辅助缺失显式保留；BLE 真实完整率、MTU23 的可用性、设备堆余量/栈高水位/期限仍须纯观测实测。模拟浏览器发送 fixture 不能证明无线吞吐。
- 真实步态收益、时间相位映射、IMU 同步采集和运动状态识别均未完成。记录中的状态是 AFO 获取/跟踪/失效生命周期，不是上楼/下楼/转弯等动作识别结果。

## 第三批具体接续

1. 在用户另行安排的设备仅观测会话中，核对设备 capability、固件哈希对应构建和传感源时钟；先测记录完整率、heap、栈高水位及控制耗时。当前没有自动烧录安排。
2. 按稳态、加/减速、左右转/掉头、不对称、停顿和启停收集带时间标签的记录，保存完整原四类相位及辅助字段；优先保证数据来源与缺失可追溯。
3. 从本批 CSV/JSONL 的 `afoAuxWords` 经 `decodeAfoAux` 提取逐侧频率误差、变化响应延迟、重建/残差、有效覆盖率、失效/恢复时长和事件映射刷新；以主链路一致性为前提评估新增信息，而非把相同编码器重复计票。
4. 先验证辅助诊断价值和阈值，再进入第四批腰部 IMU 同步；第五批按地形、转向、姿态、节奏多分量组织状态，允许未知，并独立评估有界辅助更新。接口存在不等于识别完成。
