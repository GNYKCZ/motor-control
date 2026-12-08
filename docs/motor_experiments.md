# 电流环频响测量和低速齿槽补偿

两个实验沿用 STM32F103C8、MT6701、现有 12 V 台架和 [Keil 工程](../firmware/stm32f103/MDK-ARM/m1_sampling.uvprojx)。实验需手动选择编译模式，复位后等待 READY，再按 PA12 启动一次，沿用原供电限流、位移、反馈超时、STOP 和故障停机。

## 电流环频响

在 Keil 的 C/C++ Define 中设置 `BOARD_REF_KI=150`，移除 `BOARD_DQ_REFERENCE_MA` 及已有的关节模式宏，加入 `BOARD_CURRENT_FRF_HZ=20`。另可切换到 40 或 100 Hz，分别构建和采集，保持其他条件一致。

- 原 1 kHz REF 电流控制和 PWM 时序继续运行。q 轴参考为零均值、峰值 8 mA 的正弦，首尾各 25 ms 按原时间包络收放，总长 250 ms。d 轴参考为零。
- 等串口导出完整的 250 条 `P1D1`，核对 `FW1` 模式 `DQ_REF_FRF`。`P1D0` 的 `ref` 字段在此模式中表示频率 Hz。配置号为 `0x40400 + Hz`。启动空闲时可能先发一条 0 样点预览头，分析使用动作完成后的结果头。
- 分析程序核对 CRC、结束原因、节拍和参考波形，使用 50–200 ms 的板端时标并带直流项做正余弦拟合。输出闭环电流参考到反馈的幅值比、含采样和执行延迟的相差、拟合残差和是否触及电压限幅。反馈基波太弱、拟合残差过大或分析窗口出现限幅时，幅值比和相差输出 `null`。结果使用现有名义电流换算，三个频点是初步频响测量。

```powershell
python tools/motor_experiments.py frf path/to/frf20.log path/to/frf40.log path/to/frf100.log
```

## 局部齿槽补偿

1. 设置 `BOARD_REF_KI=150`，移除 `BOARD_DQ_REFERENCE_MA` 和 `JOINT_PI_CURRENT_TEST`，加入 `BOARD_JOINT_MODE=1,BOARD_JOINT_COGGING=1`。启动版本模式应显示 `JOINT_COGGING_SCAN`，配置号为 `00040301`。
2. 在同一起始机械角重复 2 s 低速扫角。参考路径为 0 → +36 → −36 → 0 mrad，匀速段速度幅值约 80 mrad/s。每次只记录一次 Reset 和一次启动，保留 200 条 `P1J1`，日志包含编码器绝对计数、实测 `iq`、用于控制的速度和补偿量。
3. 至少采两条独立训练日志及一条独立留出日志。脚本按动作样点识别重复采集，保留各原始文件的 SHA-256。它按绝对机械角分箱，匹配近似匀速的正反向数据，对双向电流取均值以减小方向奇对称摩擦的影响。训练数据决定连续角区间及去常量后的前馈表。留出扫角须覆盖整个选定区间，并在该区间显示可辨波动和残差下降，才允许导出。命令只创建新表，已有表由操作者保存。
4. 导出表后将 `BOARD_JOINT_COGGING=1` 改为 `=2`，Rebuild 后读取 `JOINT_COGGING_FF`，配置 `00040302`。表以编码器绝对机械角查询，允许越过编码器原始零点。表区间内线性插值，域外目标补偿为零。补偿最多 ±3 mA、每 10 ms 变化不超过 1 mA，与原串级 PI 的 ±14 mA、2 mA/拍叠加后仍在原 ±20 mA、4 mA/拍边界内。
5. 保持同一固件版本、硬件、供电、无载条件和起始角做补偿开关 A/B，记录测试表和映像哈希。比较程序报告匀速段速度跟踪误差、位置误差与反馈电流峰值。表通过留出验证只说明角度相关电流可复现，实际速度改善由开关 A/B 确认。若电机、编码器安装或换相标定变化，重新采表。

```powershell
python tools/motor_experiments.py cogging-fit --train path/to/train1.log path/to/train2.log --holdout path/to/holdout.log --header firmware/stm32f103/board/joint_cogging_table.h
python tools/motor_experiments.py cogging-compare path/to/off.log path/to/on.log
```

`joint_cogging_table.h` 由台架数据生成，并通过 Git 忽略规则留在本机。只有补偿开启构建需要它。首版只覆盖实测角区间，结果按电流等效补偿量报告。

## 验证

```powershell
python -X utf8 tools/test_motor_experiments.py
python -X utf8 tools/test_ref_current.py
python tools/verify_m1.py --source-only
```

已验证解析与合成数据的已知幅相、绝对角跨零、留出拒绝条件、补偿表生成，并通过生产 ADC、PendSV、UEV 路径核对三种频率、扫角和补偿输出。补偿开启的构建使用隔离的合成表。当前软件证据和 Keil 记录位于本地 `build/motor_experiments`。台架频点响应、实机齿槽表和实机开关效果待测。
