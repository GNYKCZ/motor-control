# STM32 FOC 工程交接

当前 Keil 工程选择独立 Q20 电流基线，Kp=0.5、Ki=150。速度和位置外环已接入，分别用编译选项启用并逐环整定。模式选择见[三环构建说明](speed_loop.md)。下文保留接入速度环前的 Q20 板端证据。

## 接入速度环前的基线

仓库 D:/FOC_Projects/motor-control，分支 work/issue-1-dq-current-loop。Keil 入口见 [m1_sampling.uvprojx](../firmware/stm32f103/MDK-ARM/m1_sampling.uvprojx)，用户本地 DAP 设置有未提交改动，应保留。整理版串口标识 15-14-27，默认 DQ_REF_Q20_10NF_ADC250，配置 40008。用 git status 和 git log 核对接手时实际状态。

## 模块与时序

- board 层拥有 ADC、SPI/DMA、UART 与 PWM 门控。TIM2 在约 175µs 启动 SSI，250µs 触发双 ADC。ADC 中断验证并交付样本，PendSV 执行电流环。
- app 层管理静止采零、PA12 动作资格、控制邮箱、输出代次和故障日志。主循环处理低频反馈、按键、命令与串口导出。
- control_core 是纯计算。REF 根据采样对应的已生效 CCR 估算偏移，扣除一次后进入 Clarke/Park、PI、逆变换和 SVPWM。phase14 使用查表插值。TIM1 自然更新时加载三路 CCR 并确认后才采纳临时积分。
- 载波约 20 kHz，控制约 1 kHz。保留跨周期拒绝、失联停机、STOP、Break、位移与原始电流检查。旧 200/500µs 人为预算已从默认 REF 路径去除。PWM 停止不能证明功率桥高阻。
- PWM 等待阶段已改用有名字的枚举，数值保持原诊断含义。CCR 上下限集中到 board_config.h，REF 表长由范围推导。历史模式和回归资料仍用于查证与对照。

[代码阅读指南](code_reading_guide.md) · [历史排查、资料与面试复盘](interview_project_retrospective.md) · [实验与协议记录](dq_current_loop.md)

## 验证状态

零参考 02-19-21 与 Q20 02-19-33 均有板端 ACTION_DONE、f=0、250条记录，约250.27ms。Q20 平台 iq 平均19.13mA，平均绝对误差1.37mA，未触及PWM限幅。启动首帧有明显瞬态，下降末帧参考约1mA而 iq 仍约13mA。整理版尚无新板测。绝对电流和电零位仍缺独立标定，速度与位置闭环尚未完成。

整理版的 REF 零参考、Q20 和历史四点诊断主机回归均通过。Keil 0 错误、1 条既有警告，静态栈估算 1984/2048 字节。日志见本地 build/cleanup_ref.log、cleanup_diag.log、cleanup_keil_result.log 和 cleanup_keil.log。

主机回归入口为 tools/test_ref_current.py 和 tools/test_dq_current.py --ref-shadow-only。目标用原 Keil 工程 Rebuild。板测由用户烧录并操作，Reset 后等待 READY，再按 PA12 一次。完整保存 FW1、P1R2、P1D0、P1D1，失败时保留 P1K1 和 P1E1。P1E1 用于已有电流或位移诊断，P1K1 记录第一次设备或提交拒绝。

## 后续对话从这里接手

优先用现有 Q20 基线做一个可比较的 PI 调参实验。先用主机模型对比候选，再开展授权的板端 A/B。每次只改一个增益，保持供电、触发相位与参考曲线一致，对比平台误差、下降残余、超调和波动。当前 Kp=0.5 V/A、Ki=150 V/(A·s)，本批未调参。把启动采样瞬态单独观察，避免用它直接推断 PI 增益问题。下一对话先读 [工程约定](../AGENTS.md)，核对用户授权、工作树和最新实测再推进。

后续PI对照已准备Kp1候选B，默认固件30-20-04，40009。板端待测，模型仅显示下降段小幅改善及其他指标轻微代价，见[PI对照计划](pi_kp_comparison.md)。
