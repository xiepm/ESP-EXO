# GitHub 上传：0.11.48 与网页实时恢复

上传日期：2026-11-28（北京时间）。目标仓库：https://github.com/xiepm/ESP-EXO 。

## 内容

- 当前固件源码、ESP-IDF 配置、主机测试、网页源码与依赖锁文件。
- 本地开发期间的算法、协议、诊断及网页修改说明。
- `firmware/0.11.48/`：已烧录的 BIN、ELF、启动程序、分区表、配置、烧录参数及 SHA256 manifest；上传前逐一核对 7 个文件哈希。
- [验证摘要与日志](evidence/release-0.11.48/)：网页 353 项测试、类型检查、构建、浏览器模拟 GATT / 断流恢复 / IMU 测试、25 组助力回归（24 组既有回归及 1 组柔顺回归，分别见 `assist-native-tests.txt` 与 `assist-smoothing-tests.txt`）、18 组相位回归，以及烧录核验摘要。

源码从原 `codex/archive-0.11.23` 提交继续，使用 `codex/release-0.11.48` 分支整理并快进更新 `main`。原归档分支保留。

未纳入本次上传：本机依赖、构建缓存、浏览器 IndexedDB 记录、Downloads 测试原始文件、output 临时产物，以及未跟踪的 0.11.25–0.11.47 历史二进制归档。它们保留在本机。历史文档中部分 `output/` 路径是本地证据索引，GitHub 上的精选验证结果以上述 evidence 目录为准。

## 网页运行

```sh
cd web-bluetooth-console
npm ci
npm run build
npm start -- --hostname 127.0.0.1 --port 4174
```

浏览器打开 http://127.0.0.1:4174/exo 。需要支持 Web Bluetooth 的 Chrome / Edge，Linux 说明见网页 README。GitHub 仓库保存网页源码；本次没有发布独立公网网站或 GitHub Pages。

## 验证边界

0.11.48 固件此前已烧录且版本、ELF 哈希及待机状态核验通过。当前网页恢复测试使用隔离的模拟 GATT，未完成同版本实机断流复测；助力柔顺化的真人体感仍待穿戴测试。本次上传不操作设备。
