# ESP-EXO 网页上位机

配套固件 **0.11.48**，当前说明更新于 **2026-11-28**。网页提供低频配置、启停、实时显示和记录；100 Hz 相位与助力计算在 ESP32-S3 本地完成。

- [完整操作说明](../docs/web/WEB_OPERATION_GUIDE.md)
- [步态相位与助力链路](../docs/architecture/PHASE_AND_ASSIST_0_11_48.md)
- [验证结果与上传范围](../docs/e-bgpo/GITHUB_UPLOAD_20261128.md)
- [历史发布记录](HISTORY.md)

## 安装与运行

需要 Node.js >=22.13.0、支持 Web Bluetooth 的 Chrome / Edge、系统蓝牙可用。以下命令从本目录执行：

```sh
npm ci
npm run build
npm start -- --hostname 127.0.0.1 --port 4174
```

打开 **http://127.0.0.1:4174/exo**，保持服务终端运行。开发模式可用 `npm run local`，默认地址为 http://localhost:4173/exo 。Windows PowerShell 可使用 `npm.cmd`，已有 `start-local.cmd` 入口启动开发服务。

GitHub 托管源码，本次未发布公网网站。电脑上的 localhost 不能直接用于手机访问；根路径 `/` 是旧通用终端，产品页面使用 `/exo`。

### Linux Chrome

4174 服务启动后，在本目录执行 `bash ./open-chrome-linux.sh`。脚本通过专用 Chrome 配置启用 Web Bluetooth，固定访问 http://127.0.0.1:4174/exo 。若系统只有 Chromium 或不同 Chrome 安装路径，需要相应调整脚本中的浏览器路径。

专用配置目录为 `${XDG_CONFIG_HOME:-$HOME/.config}/esp-exo-chrome`，用于持续保存授权和记录。普通 Chrome、专用 Chrome 配置、不同主机名或不同端口拥有不同的浏览器存储。切换前应从原窗口导出记录；上传 GitHub 不会备份 IndexedDB。

## 五个栏目

| 栏目 | 当前用途 |
| --- | --- |
| 连接 | 选择设备、握手、固件身份、主控/CAN 状态和 IMU 只读信息 |
| 设置 | 装配方向、穿戴零位、基础控制配置及读回 |
| 运动 | 双高斯参数、输出上限、执行方式、保存核对和独立 START/STOP |
| 实时数据 | 相位/角度/力矩/IMU 波形、图表隐藏排序、采集、记录及回放 |
| 数据记录 | 本地记录列表、导出、载入回放 |

## 相位和助力的显示语义

当前主相位使用本侧最大屈髋峰作为 0%。A 为事件时间观测，B 为几何运动进度；默认 B 到时间相位的映射未声明标定，因此 B 有曲线不代表参与控制。辅助 AFO 只作对照。

开启同帧直通后，满足输入和数值检查的内部估计直接成为最终有效参考。对外相位质量不缩放力矩，相位层的运动状态/新锚点要求已旁路；估计器内部的质量加权及下游运动/输出保护保留。详见[架构说明](../docs/architecture/PHASE_AND_ASSIST_0_11_48.md)。

双高斯新草稿默认为最大幅值 15 N·m、伸/屈髋各 6 N·m、中心 20%/70%、σ 各 8%，默认双侧联动。已有草稿会恢复；连接不会自动把草稿写到设备。设备曲线保存在 RAM，重启后需重新保存、读回核对；START 使用本轮锁存参数。

## 实时数据与蓝牙恢复

- 波形通常 10 Hz；IMU 姿态目标约 8 Hz，随 BLE 延迟调整。它们不是完整的 100 Hz 控制轨迹。
- 每图可隐藏、拖动排序或上移/下移；“图表管理”恢复显示和布局。隐藏不停止采集或记录。
- “暂停显示”保留采集和记录，“继续显示最新波形”跳到最新数据。
- 请求采集后连续 3 秒无新波形会重新订阅并恢复遥测，每轮最多两次；连续正常收样 5 秒后重置重试次数。判断依据是推进的波形序号，不是仅有 ACK 或 IMU 回复。
- 扩展遥测被拒绝时回退到 5 Hz 基础波形；无新采样时先解除旧订阅再重新订阅，依次关闭辅助 AFO 详情、关闭扩展追溯与批量通知。降载状态和“重试完整遥测”入口直接显示，助力设置不变。
- 手动停止遥测不被自动重开；历史回放不启动自动恢复。解析失败和恢复失败直接提示。
- GATT 会话失效后重新握手，不重放旧 START 或配置。断开蓝牙、停止遥测、关闭网页均不等于停止外骨骼。

[AFO 模式空白波形修复](../docs/e-bgpo/WEB_AFO_LIVE_RECOVERY_20261130.md)、[断流恢复说明](../docs/e-bgpo/WEB_LIVE_RECOVERY_20261128.md)与[蓝牙/图表布局说明](../docs/e-bgpo/WEB_GATT_LAYOUT_20261128.md)记录具体实现。

## 开发验证

```sh
npm test
npx tsc --noEmit
node --test tests/*.test.mjs
```

`npm test` 包含生产构建和显式登记的回归组；最后一条枚举全部测试文件。本次全部测试为 **355 项通过**，TypeScript 与生产构建通过。模拟浏览器覆盖 GATT 异常、缺首帧、途中断流、重连、暂停、记录与回放；它们不能替代实机穿戴验收。

| 文件/目录 | 职责 |
| --- | --- |
| `app/exo/page.tsx` | 页面、连接会话、BLE 事务及采集控制 |
| `lib/exo-ble-protocol.ts` | 协议编解码 |
| `lib/exo-telemetry-stream.ts` | 同帧遥测组装和记录字段 |
| `lib/exo-telemetry-watchdog.ts` | 有限次数断流恢复状态 |
| `app/exo/telemetry-scope.tsx` | 实时与回放波形 |
| `app/exo/waveform-grid.tsx` | 图表顺序与隐藏状态 |
| `lib/exo-gaussian-tuning.ts` | 曲线草稿、公式和设备参数检查 |
| `lib/exo-walk-recording.ts` | 记录、导出与持久化 |

BLE 控制不依赖 D1/R2。仓库沿用 vinext/Vite 的构建结构，不应把本项目当成可直接复制到 GitHub Pages 的静态 HTML 页面。
