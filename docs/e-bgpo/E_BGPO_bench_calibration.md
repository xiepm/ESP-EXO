# 本机台架 CSV 标定工具

目前没有本机台架记录。仓库硬件配置中的 measured 为空，状态为 `PROVISIONAL_NOT_HARDWARE_CALIBRATED`；合成测试不会把它改为已标定。

## 导入格式

UTF-8 CSV，一行对应一侧的一帧源反馈，保留原始顺序，不排序、不插值、不复制上一帧填补缺失：

```csv
segment,side,source_timestamp_us,source_count,epoch,angle_deg,motor_velocity_deg_s,receive_timestamp_us
```

- segment：`static`（人工确认静止）或 `motion`（人工安排的动态记录）；不能凭算法速度小就自动宣称是静止。
- side：`left` / `right`。angle_deg、motor_velocity_deg_s 已转换为统一人体髋坐标，屈髋为正。不要再次应用减速比或方向。
- source_timestamp_us、source_count：反馈帧的真实源签名。当前固件源时间实际是主控接收处理时间，应在采集说明中保留这个事实，不能标成驱动器硬件时钟。
- epoch：零位、展开位置、坐标或时钟复位后更换。receive_timestamp_us 必须与 source_timestamp_us 同一时钟域；PC 和 MCU 未同步时不能直接相减。
- 可选 motor_velocity_timestamp_us：有证据的速度有效测量时间；缺省使用源帧时间，并通过动态数据估计其相对于角度差分的延迟。
- 可选 control_timestamp_us：控制快照消费该帧的时刻，与源时间同一时钟域；提供后才能计算消费时的新鲜度。

不能用网页 10 Hz 重采样曲线冒充逐帧原始数据；不能用 Molinaro 的 enc_velo 冒充驱动器独立速度。

## 使用

在项目目录执行（输出路径与人体统计配置分开）：

```bash
.venv/bin/python tools/geometry_bench_calibrate.py /absolute/path/bench.csv \
  --hardware-id EXO-device-serial \
  --output config/e-bgpo/hardware_calibration.json
```

工具读取 CSV、写入独立硬件 JSON，不连接串口，不发送电机命令。已有输出 scope 不是 hardware_only 时拒绝覆盖。

## 计算与解释

静止段按连续源帧分块，分别报告角度、角度差分速度、原始电机速度的 MAD、稳健 sigma、标准差和分位数。每段先扣除自身中位数；同时保留静止原始电机速度中位数，避免把偏置藏在去中心化中。

差分按真实 dt 计算并标到两个位置的时间中点。动态段扫描延迟，在同一公共时间区间比较两路速度，先去残差中位数估计延迟，再报告原偏置、RMS、绝对残差分位数和相关系数。正延迟表示驱动器反馈速度滞后。方向一致的零交叉独立给出换向响应延迟与校正后的时间残差。

搜索范围、异常间隔倍数属于初始假设，写入 method_assumptions；测得的分布属于 HARDWARE_BENCH_MEASURED。候选延迟落在搜索边界、动态信号变化不足或缺某类数据时，不自动宣称参数可靠。换向噪声、非恒定延迟、不同速度区间应通过分段记录进一步检查。

计数重复、丢失、时间回退、相同计数但时间变化、相同时间但计数变化、epoch 变更和大间隔分别计数。异常边界处断开计算，不跨界差分或拟合。相同角度但计数正常递增属于合法静止数据，不能当成重复帧。

receive−source 只反映这两个记录时刻之差。若两者均为主控接收时刻，零值不代表驱动器没有延迟；没有 control_timestamp_us 时也不证明控制时数据新鲜。部署保护阈值需要结合实测分布和容许风险另定，工具不会把 P99 自动宣称为安全边界。

人体参数来自 `human_motion_parameters.json`，该工具不会读取或覆盖它。穿戴验证来自 `wear_validation.json`，台架通过也不会自动把穿戴状态标成已验证。
