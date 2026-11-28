# 0.11.48 助力柔顺处理

已分析 fe626bcf 实测并修改实际力矩命令链，完成固件构建及软件回归。已按用户后续指令烧录并核验 0.11.48，**尚未完成穿戴验证**。不能把合成输入测试的改善当作真人测试结果。

## 实测证据

输入：`/home/xpm/Downloads/exo-walk-2026-11-28T12-38-42.540Z-fe626bcf.csv`，SHA256 `5c0dc7f10f6009ce927fb94d949696a2822c42c0eca773060e0161e5fc46ff63`。固件 0.11.47，561 帧、56 秒、约 10 Hz；最大设置 15 N·m。相邻记录不是相邻控制周期，不能据此断言 100 Hz 的瞬时变化率。

| 指标 | 左 | 右 |
| --- | ---: | ---: |
| 完整同帧追溯 | 558 | 559 |
| 有数值的相位 | 341 | 285 |
| 原始曲线峰值 / N·m | 9.999 | 9.998 |
| 最终命令峰值 / N·m | 9.991 | 9.973 |
| 相邻约 100 ms 最大命令变化 / N·m | 9.641 | 9.973 |
| 相邻变化超过 2 N·m 的次数 | 131 | 80 |
| 位置估计速度大于 20°/s、相位无数值的追溯帧 | 64 | 95 |
| 记录期间相位重置计数增加 | 7 | 6 |

两侧质量处理前后力矩逐帧相等，置信度已经不再缩放助力。记录没有 AFO_REARM_REQUIRED；可用性原因是 NONE 207 帧、AFO_ACQUIRING 354 帧。运动包络及方向检查也多次撤力。原实现上升沿允许至 250 N·m/s，下降沿又被瞬时目标上限覆盖；因此即使高斯函数自身连续，最终命令仍会出现尖锐转折。不能直接关闭方向/静止检查来换取一条漂亮曲线。

记录中实际模板仍接近 10 N·m，不能把网页后来设置的 6 N·m 默认值当作本次设备的实际参数。烧录后应重新保存并读回曲线。

## 论文和开源依据

- Kang 等，IEEE RA-L 2021，*Real-Time Gait Phase Estimation for Robotic Hip Exoskeleton Control During Multimodal Locomotion*，DOI 10.1109/LRA.2021.3062562：[论文](https://pmc.ncbi.nlm.nih.gov/articles/PMC8488948/)、[作者 PDF](https://pratikkunapuli.github.io/assets/pdf/kang2021realtime.pdf)。文中以相位驱动高斯叠加力矩轮廓，并讨论变速/模式转换的相位估计问题。这里保留现有周期高斯和用户的相位原点；没有照搬其绝对相位位置或机器学习模型。
- Williams 等，Science Robotics 2025，*OpenExo: An open-source modular exoskeleton to augment human function*，DOI 10.1126/scirobotics.adt1591：[补充材料](https://theopenexo.nau.edu/wp-content/uploads/wpforo/default_attachments/1758037360-sciroboticsadt1591_sm.pdf)。其髋关节控制用样条连接力矩节点，并通过移动周期边界避免跨周期不连续。借鉴的是连续轮廓及过渡原则；其 84% 周期偏移基于足跟触地坐标，不能直接套用本项目的髋屈曲峰值原点。
- [OpenExo 源码 FranksCollinsHip](https://github.com/naubiomech/OpenExo/blob/523852aaa184e9b3cf6b67ffcb4316a07c09ba0a/ExoCode/src/Controller.cpp#L1101) 的样条端点斜率为零。核对版本为 `523852aaa184e9b3cf6b67ffcb4316a07c09ba0a`。未直接复制其控制器；本项目保留用户可调的双高斯。

两级 15 ms、60 N·m/s 以及速度收尾比例是本项目的首轮工程选择，**不是上述论文给出的通用最佳参数**。这次是前馈力矩命令柔顺处理，不是新增交互力闭环或阻抗控制。

## 修改后的控制链

`内部相位 = 最终参考 → 原高斯 → 启动渐入 → 运动幅度/速度包络 → 方向检查 → 短时平滑与双向变化率限制 → 力矩/功率/输入保护 → CAN`

1. 只在共享步态的产品助力路径加入两级因果一阶滤波，每级 15 ms，按真实 dt 更新；在 100 Hz 附近低频群延迟约 30 ms。不改变相位值，不给相位加提前量，不改变网页原始记录。
2. 普通上升和下降沿均限制到 `min(配置变化率, 60 N·m/s)`。低配置限速仍生效。原下降沿的“不得高于瞬时高斯值”改为独立的峰值、强度、启动、运动包络上限，因此正常下降能平滑过渡。代价是短暂力矩尾部和峰值延迟。
3. 接近正常运动反向时提前按速度逐渐收尾。完整增益速度取 `max(原阈值+17, min(80, 0.25×π×冻结参考幅度/周期))`，不会比旧包络更早给满助力。
4. 确认反向、静止、无相位数值、无效/过期输入、急停、撤销授权及保护故障均优先归零，清除平滑历史；恢复后从零建立命令。相位丢失仍可能有安全撤力，不能承诺每种故障边界都连续。
5. 当前运动包络、配置上限和功率上限可立即压低输出，优先于 60 N·m/s，因此这个数值不是安全撤力的速度上限。原始速度及位置估计速度保护保留。
6. 同帧相位直通、置信度只诊断、相位层许可旁路保持。普通 bench/旧 AFO 路径不启用本次平滑。九级诊断格式不变，平滑结果包含在第 5 级“限幅后”，上游阶段仍为未平滑目标。

## 验证

24 组既有助力回归、新增 1 组柔顺回归、18 组相位/观测回归通过。包括实际 runtime → assist → controller 主机链、零置信度、反向立即归零、停止不超过 30 ms、输入/时序故障和恢复、限幅/功率限制。硬件 CAN 为测试桩。网页构建、TypeScript 及全部 349 项测试通过；已重启 4174 生产控制台并确认页面可访问。

下面由相同合成 100 Hz 输入分别运行修改前、后的真实 C 算法得出，使用 6 N·m、20%/70%、σ=8% 模板，统计稳定段左侧；不是插值重建人体记录。

| 合成场景 | 指标 | 0.11.47 | 0.11.48 |
| --- | --- | ---: | ---: |
| 1 Hz 平稳相位 | 峰值 / N·m | 6.000 | 5.696 |
| 1 Hz 平稳相位 | 峰值位置 / 周期 | 70% | 73% |
| 1 Hz 平稳相位 | 单周期最大命令变化 / N·m | 1.034 | 0.421 |
| 1 Hz，10 Hz 的 ±2% 相位扰动 | 单周期最大命令变化 / N·m | 1.953 | 0.600 |
| 同上 | 力矩变化率 RMS / N·m/s | 59.24 | 29.34 |
| 2 Hz 平稳相位 | 峰值 / N·m | 6.000 | 5.039 |
| 2 Hz 平稳相位 | 单周期最大命令变化 / N·m | 1.948 | 0.843 |

2 Hz 的 0.843 N·m 来自运动保护收尾，允许超过普通平滑限速。快步峰值衰减更明显，后续应结合新实测与穿戴者反馈评估，不能仅按幅值损失补大力矩。

![合成测试对比](evidence/release-0.11.48/synthetic-comparison.png)

证据目录 `output/assist-smoothing-fe626bcf/`：`audit.json`、`recorded-chain.png`、`before-synthetic.csv`、`after-synthetic.csv`、`native.log`、`smoothing/`、`phase.log`、`web-retest.log`、`tsc.log`、`build.log`。分析工具为 `tools/assist_smoothing_audit.py`；控制器新增测试为 `tools/adaptive_smoothing_test.c`。

固件包 `firmware/0.11.48/`，应用 822352 字节，分区剩余 22%，保留 -O2、240 MHz。已通过 USB 烧录、版本及 ELF SHA256 读回一致，未发送 START。软件及待机设备验证已完成；相位丢失、机械振动、绑带相对运动与人体感受仍须实测区别，当前 10 Hz CSV 不能唯一识别这些因素。

## USB 烧录与待机核验

设备 MAC `84:c7:bb:4a:90:e8`。烧录前读取到 0.11.47，发送 STOP 后确认 IDLE、输出关闭。启动程序、分区表、应用三个段均通过 esptool 哈希验证，未擦除 NVS。烧录后读回 0.11.48，ELF SHA256 `27b64b465b436bf5b3f8cf98b264e202059683b493481eb417415eb5e72010a1` 与固件包一致，boot ID 780583374。

设备保持 IDLE、START requests=0，控制器未授权，双侧最终力矩为零。待机约 14.6 秒统计：100.000 Hz，最大周期 10.484 ms、最大执行 6.179 ms，deadline miss / skip / output error 均为 0。这不是穿戴负载测试。证据见 `output/assist-smoothing-fe626bcf/flash/{before.json,flash.log,after.json,verification.json}`。
