# Motor Control

[工程交接](docs/HANDOFF.md)记录当前基线、验证证据和下一步实验。

Keil 工程当前默认构建[独立电流换向试验](docs/speed_loop.md)，验证 q 轴电流由正转负以及回零的响应。完成电流、速度和位置环台架验证后，可通过编译配置切换到[关节轨迹与抗扰实验](docs/joint_tracking.md)。

[电流环频响与低速齿槽补偿](docs/motor_experiments.md)记录两个独立的可选实验、串口分析命令与离线验证。

从[代码阅读指南](docs/code_reading_guide.md)看电流内环的调用链、IRQ 时间轴和实测边界。日常使用[Keil 工程](firmware/stm32f103/MDK-ARM/m1_sampling.uvprojx) Rebuild，再用 DAP 下载。

当前默认关闭M3B3周期刷屏。Reset自动准备采零但不启动电机；READY后新PA12手势才触发一次动作，串口保留状态/STOP和CRC数据。停止PWM不保证固定高EN功率桥高阻。

## 历史分期材料

以下记录保留各阶段当时的边界，不能当作当前默认行为：

- [M1仅采样基线](firmware/stm32f103/README.md)、[首次按键动作](docs/first_local_output_test20.md)。
- [FOC数学M2a](docs/m2a_foc_contract.md)、[PI数学M2b](docs/m2b_current_control_contract.md)、[零偏M2c](docs/m2c_sensor_contract.md)。当时尚未接板端的结论已被后续集成取代。
- [反馈历史观察](docs/m3b_feedback_integration.md)、[换相标定](docs/current_angle_calibration.md)、[七点扫描设计](docs/commutation_scan_design.md)。当前不是默认七点扫描。
- [当前电流环实现与历史演进](docs/dq_current_loop.md)。

同级的 `../资料/` 是本地参考资料目录，不属于本仓库，不上传 GitHub。需要借鉴套件源码时，按具体学习任务引入必要文件，保留原作者说明，并核对相关许可。

M3a 新增[连续机械角与两种速度估算](docs/m3a_feedback_contract.md)：显式状态、真实时间差和固定窗口，
主机合成轨迹用于验证量化/噪声与延迟；实机性能尚未验证。

M3b 增加[板端反馈路径的软件集成](docs/m3b_feedback_integration.md)：原始流逐帧检查、
每10帧有界交接、前台计算连续角和两种速度，M3B1分别导出有效状态。
用户自烧录M3B1后报告`f=8,fo=1`，板端反馈检查未通过，确切二进制未经独立核验。
后续[M3B2分步导出与计时诊断](docs/m3b_timing_check.md)已取得用户故障摘录：
多个日志步骤超过约1ms输入间隔，仍出现积压。当前[M3B3精简诊断帧](docs/m3b3_compact_log.md)
仅发16字段，删除不发送的展示换算，每poll只做一个有界整数转换。用户已自行烧录并提供正常短摘录；
这支持基础功能观察，尚不能证明持续运行质量。
真实时序/速度性能仍未验收；这不是速度闭环，PWM仍永久禁止。

## 开发与验证

P0 已按用户接受的基础功能口径完成，证据范围为下载校验和有限日志摘录；
P1 从[受控输出入口与门控设计](docs/p1a_output_gate_design.md)开始，先核实可到达的命令路径，
再确定限值并接入输出。当前固件仍为 M3B3 只采样，尚未实现 P1 输出。
首批[P1a1无输出命令往返](docs/p1a1_command_link.md)增加STATUS/STOP与固定帧CRC，
ARM/PULSE明确拒绝；用户已有一次COM9的STATUS严格匹配回执，开口破帧仍未确诊，不代表串口全工况稳定。

后续[P1a-2 一次性PWM门控设计](docs/p1a2_pwm_gate_design.md)细化三相提交、故障与期限；
默认无可输出profile，会话防重放策略与首次非零输出条件仍待确定。本项是设计，不是板端输出验收。

[P1a-2 A 软件准备](docs/p1a2a_pwm_preparation.md)实现三相门控、BKIN和独立期限及主机交错测试；
生产profile仍为空，ARM/PULSE拒绝，未执行板端输出。

1. 每个独立工程放在本仓库内的独立子目录，并提供自己的构建和接线说明。
2. 修改后先完成适用的编译或软件验证，再进行硬件测试。
3. 硬件测试记录应注明板卡、电机、供电、固件版本及观察结果。编译通过不等于硬件运行已验证。
4. 使用 Issue 记录问题，使用分支和 Pull Request 管理后续修改。

软件安装包、工具安装目录、编译中间文件及本机凭据不纳入版本控制。

## AI 协作与审查

- [工程约定](AGENTS.md)：开发边界、验证矩阵和硬件操作要求。
- [Issue 工作流与可复制提示词](docs/issue_workflow_prompts.md)：按授权工作包连续推进；Design起始设计后一次性交Work，Work直接交Review，Review结论只回Work，范围内修复直接闭环，Work向用户交付。包括授权、评审工作树隔离和停止条件。
- 工作包围绕一项可用阶段成果和关键依赖推进，按实际风险选择必要验收；复用够用工具，避免局部完美导致无限扩测/重建。主线进展用新增能力/通过验收报告，真实缺陷和证据要求保持。
- [Review 包](review/README.md)：按固件、仿真、实验分别加载检查项。
- [迁移依据与研究参考](docs/ai_review_basis.md)：源仓库版本、2026 年研究启发、采用方式及限制。

本包对应 [实物路线图 #1](https://github.com/GNYKCZ/motor-control/issues/1) 与 [仿真路线图 #2](https://github.com/GNYKCZ/motor-control/issues/2)。文档交付不代表这些路线图已实现。首次开发确定用户授权的可验收工作包，可包含多个依赖步骤；包内连续推进，不能从路线图推断无限授权。小改动设计写PR说明，重大架构/物理语义另审；缺少编译器、MATLAB或板端数据时如实记录缺口。


当前Issue #1增量：默认Keil目标准备[受限d/q电流闭环](docs/dq_current_loop.md)，
零参考、PA12一次手势、1kHz控制/20kHz载波、停机后有限RAM记录。软件实现与板端跟踪验收分别记录，
单U结果仅给条件电零位候选，尚不代表完整P1冻结或绝对电流标定。


当前板端排查入口为 DQ_VEC0 四点占空比标定：一次 PA12 手势内输出三相 0/30/50/70% 各 20ms，
PI 不参与输出，只取每点后 10ms 均值，用于标定 #26 的共模测量偏移（M2）。它不表示闭环验收通过，
详见上述电流环契约末节。0% 为低侧常通制动状态，标定期间电机必须静止。
该诊断仍带配置快照与逐条原始记录（P1T*帧，停机后按序CRC导出），用于区分配置、引脚、
采样时序与实际功率输出；记录功能仅通过主机注入与目标构建验证，板端仍未运行。
