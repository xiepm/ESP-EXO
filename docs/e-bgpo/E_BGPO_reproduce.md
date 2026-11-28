# 重现命令

在 `/home/xpm/EXO` 执行。下载、回放和标定均不连接硬件或启动电机。

```bash
# 下载并校验全部34名被试；固定划分随审计生成。
.venv/bin/python tools/geometry_data_audit.py output/e-bgpo/data --download --workers 24 --download-timeout-seconds 3600
# 对极慢下载可停止上条进程后断点分块；不能让两个下载器同时写同一文件。
.venv/bin/python tools/geometry_download_ranges.py output/e-bgpo/data
# 完整数据统计（正式报告不允许 --allow-partial）。
.venv/bin/python tools/geometry_public_statistics.py
# 只读取训练/验证被试拟合，选择M0/LUT。
.venv/bin/python tools/geometry_mapping_fit.py
# 锁定模型后进行独立测试；调用实际C代码。
.venv/bin/python tools/geometry_replay.py
# 合成测试，包括CSV标定工具；不生成本机实测结果。
.venv/bin/python -m unittest discover -s tools -p test_geometry_offline.py -v
```

`geometry_public_statistics.py` 的缓存受原始归档 SHA256 和参考规则双重校验。`geometry_mapping_fit.py` 保存C源文件哈希、输入统计哈希、划分和预先选择规则；回放时检查源文件未改变，防止用旧拟合结果评价新实现。

本机CSV标定命令见 `E_BGPO_bench_calibration.md`。标定输出仅可写 scope=hardware_only 文件。公开人体参数、硬件标定、穿戴验证分别保存，禁止互相覆盖。
