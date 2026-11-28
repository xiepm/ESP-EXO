# 0.11.27：连接握手修复与 BLE 传输稳定性

基于当前 0.11.26 工作树构建，步态估计和 AFO 策略 14 保持不变。本次未烧录设备。

## 故障原因

截图中的“设备返回了 ack，但当前操作需要 gaitStatus”来自固件状态编码失败。
0.11.26 的估计器在输入有效但尚未建立相位时返回有效的零置信度；旧的
`exo_ble_protocol_encode_gait_status()` 却要求没有有效相位时置信度只能为
`0xffff`。因此静止/ACQUIRING 快照编码返回 false，BLE worker 将其转换为
GET_GAIT_STATUS 的 INTERNAL_ERROR ACK（0x13），网页握手失败。

修复允许置信度独立于相位存在，保留 0..10000 和 0xffff 的范围校验。
相位有效位、双侧 overall-valid 和步频规则仍严格校验。未建立相位时网页显示
置信度 0、相位和步频缺失，不把它当成步态已锁定。

## 传输调整

- 遥测按通道数和采样率选择间隔，最多 10 ms。7 通道 20 Hz 从固定等待
  `5 + 6×10 = 65 ms` 降为 `5 + 6×6 = 41 ms`，避免发送侧等待时间本身
  超过 50 ms 采样周期。这里是软件等待预算，不是实测空口吞吐。
- 命令响应发送期间遥测让出发送缓冲；响应缓冲不足时最多等待约 250 ms，
  每次检查连接会话。控制循环不执行这些等待。
- 已收到 BUSY/NOT_READY 的 GET 查询最多再读两次，间隔 150/300 ms，使用
  新 request_id，避免重复命中固件缓存的旧错误 ACK。控制命令不采用此重读。
- 未收到 Notify 时仍只使用同 request_id、同字节重试一次，保持幂等缓存语义。
- 排队事务执行前核对连接代次与停止代次；排队写入执行前核对请求是否仍在等待。
  断线会清空队列引用，旧操作不能写进新连接；停止操作取消的帧不能随后写出。
- 写入超时在释放队列前使会话失效，避免后续写入与浏览器仍挂起的写操作重叠。
- 同 request_id 但不同 opcode 的迟到通知只记日志，不取消当前请求。
- 网页显示 ACK 的错误名称、错误码、opcode、request_id、detail；步态内部错误
  提示升级固件，不再只显示“响应类型不符”。

## 验证

- 相同新增测试链接旧编码器时，在第一个静止快照即失败；链接修复编码器后
  原生步态回归 8/8 通过。覆盖 300 个 ACQUIRING/STANDING 快照和置信度边界。
- 检查全部 127 个遥测通道掩码在 5/10/20 Hz 下的软件等待预算，均小于采样周期。
- 网页全量测试、TypeScript 类型检查、网页生产构建、ESP-IDF v5.5 目标构建通过。
- 隔离 Chrome 模拟 GATT 测试覆盖：静止握手/重连、暂忙、新 ID 重读、丢 Notify
  原帧重试、迟到错误 opcode、固件错误诊断。使用 BLE v1 的 0.9 身份测试基础
  通道兼容，不连接真实硬件。0.11.27 的身份/能力和策略兼容另由单元测试验证。
- 命令与遥测争用的实际表现、距离/干扰下的丢包率、长时间空口吞吐仍待真机验证。

记录见 `firmware/0.11.27/validation/`。应用包为
`firmware/0.11.27/exo_0.11.27.bin`，应用偏移 `0x10000`；完整构建的引导器和
分区表也已保存。需要更新设备固件并刷新网页，固件端修复才会生效。

## 复现

使用支持 TypeScript 类型剥离的 Node 22.13+ / Node 24：

```sh
cd web-bluetooth-console
npm run build
node --test tests/*.test.mjs
npx tsc --noEmit
```

原生测试使用 C11 编译器（也可将 `cc` 替换为 `zig cc`）：

```sh
cc -std=c11 -Wall -Wextra -Werror -pedantic -Itools/host_fakes -Imain/include \
  tools/phase9_gait_replay.c main/gait_estimator.c main/exo_sensor_snapshot.c \
  main/exo_ble_protocol.c -lm -o /tmp/exo-phase9
/tmp/exo-phase9
```

网页本地服务启动后，运行 `node tools/test_ble_transport_browser.mjs`。
可用 `EXO_PLAYWRIGHT_MODULE` 指定 Playwright 模块路径，`CHROME_PATH` 指定 Chrome，
`EXO_TEST_URL` 指定页面地址；默认页面为 `http://127.0.0.1:4173/exo`。
