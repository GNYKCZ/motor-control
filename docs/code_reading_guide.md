# 当前代码阅读指南

本说明对应注释版03-11-38。它仅补注释和运行版本标识，不改变02-19-33的控制逻辑/参数；新标识尚未板测。默认是REF动态补偿后的+20mA q电流实验，不是速度/位置伺服。

## 从哪里开始

日常打开[Keil工程](../firmware/stm32f103/MDK-ARM/m1_sampling.uvprojx)，Rebuild后用原DAP下载；AI没有代替用户上电或运行。先读[main.c](../firmware/stm32f103/Core/Src/main.c)，再读[配置](../firmware/stm32f103/board/board_config.h)、[生命周期](../firmware/stm32f103/app/motor_runtime.c)、[采样适配](../firmware/stm32f103/board/board_io.c)、[电流环](../firmware/stm32f103/app/current_loop.c)、[PWM提交](../firmware/stm32f103/board/board_pwm.c)，最后沿调用进入control_core数学模块。

| 目录/入口 | 作用 |
|---|---|
|control_core/|自研、无HAL的FOC/PI、反馈、采样换算及REF模型；C/H接口注释说明单位和状态所有权|
|firmware/stm32f103/app/|生命周期、按键/串口流程、电流环和有限日志|
|firmware/stm32f103/board/|设备采样、PWM实际门控、UART、完整包校验|
|firmware/stm32f103/Core/|外设生成配置、main用户区和异常路由；业务不复制到HAL里|
|firmware/stm32f103/Drivers/|第三方HAL/CMSIS；本说明不改厂商源码|
|tools/|主机编译、日志解析、目标构建/依赖/栈检查工具；不属于MCU运行循环|
|tests/|纯数学oracle与生产函数/寄存器语义集成；主机模型不是硬件实测|
|review/|独立审查入口和记录，不是固件模块|
|docs/|当前说明与历史分期设计/证据；旧实验参数不能直接套当前模式|
|build/|可再生构建和本地证据，不提交；不是第二份源码|

仓库当前没有sim目录或可运行Simulink模型。同级资料/例程只是参考，不是本工程编译入口。

## 自研模块地图

| 文件组（C/H） | 负责什么、读什么 |
|---|---|
|control_core/sensor_input|512点ADC零偏候选、名义A/rad换算；不宣布绝对标定|
|control_core/feedback|14bit机械角展开和速度估计；仅反馈，没有速度控制器|
|control_core/foc_math|Clarke/Park、逆变换、联合电压限幅与SVPWM通用数学|
|control_core/current_control|双轴PI与抗积分饱和；通用double及有界/phase14入口共享方程|
|control_core/ref_shadow.h|REF电路动态核：准备时double/exp，实时查预计算每相贡献并乘加；名字沿用历史shadow，当前已用于PI补偿|
|app/motor_runtime|BOOT/DISABLED/STARTING/ACTIVE/FAULT、采零、按键资格、失联/位移/原始电流停机；唯一生命周期所有者|
|app/current_loop|ADC完整包邮箱→REF→PI→预装提交→UEV确认积分；main导出停机CRC日志|
|app/command|P1C1命令CRC、STOP、自动准备/READY和版本报告；串口命令不启动电机|
|app/telemetry|历史M3B3分步格式化；默认REF关闭周期刷屏|
|app/diag_trace|历史固定矢量P1T有限追踪；默认Q20不启用该模式|
|board/sample_frame|SSI解码、帧序号/时间/原始ADC的完整包验证|
|board/board_io|TIM2触发SSI、DMA接包、双ADC、设备时钟、PendSV控制调度|
|board/board_pwm|唯一PWM所有者；CCR预装/自然UEV确认、MOE、硬截止、BKIN及首次拒绝原因|
|board/board_uart|USART2 RX/TX及错误IRQ，静态TX缓冲借用到完成|
|board/board_config.h|默认模式、版本、名义参数和实验边界；值不等于硬件安全额定|

## Reset到一次动作

```mermaid
flowchart TD
 A[Reset: main建立BOOT并禁止PWM] --> B[生成时钟/外设初始化]
 B --> C[board启动SSI和双ADC采样]
 C --> D[静止检查与512点静态零偏候选]
 D --> E[READY: 等待新的PA12按下释放]
 E --> F[一次250ms动作: q参考0→20→0mA]
 F --> G[到期或故障：立即撤MOE停止PWM，不等UEV]
 G --> H[main导出P1D0/P1D1及首次故障P1K1]
```

command的FLOW_WAIT/ FLOW_ZERO/ FLOW_READY分别表示等静止/采零/已提示按键，FLOW_FAILED/FINISHED为本次流程结束；这些不是motor_runtime运行枚举。runtime的DISABLED只表示未激励，是否READY还要看候选/输入资格；STARTING正在等待硬件开门，ACTIVE才是本次动作。

Reset不会自动运行电机；按键PA12与Reset是两件事。动作前25ms上升、后25ms下降，d参考0。电流可能滞后参考；结束不保持位置、不反向、不重试。

```text
每1ms自然UEV: 统一加载上次预装CCR
  +175us: TIM2启动SSI → SPI DMA完成编码器包
  +250us: 触发双ADC注入采样，约+252us完成 → runtime原始检查 → 完整包挂起PendSV
  PendSV: REF补偿、Clarke/Park、PI、逆变换/SVPWM、三CCR预装
下一自然UEV: 确认同代次/样本/预期周期，才采纳临时PI积分
main: 按键、低频feedback、命令和停机导出，可被控制IRQ抢占
```

TIM1是中心对齐20kHz载波，PSC=0/ARR=1800；RCR39形成1ms自然更新节拍。TIM4另行提供1MHz设备时间（1tick=1us），不要把TIM4的分频与TIM1混用。TIM2管理SSI/ADC触发相位。TIM3承担硬截止，不放低频速度估算进去。

| IRQ优先级（数字小优先） | 当前职责 |
|---|---|
|0|ADC、TIM1 Break、TIM3硬期限等；ADC只校验/交包，不计算PI|
|1|DMA完成、TIM1自然UEV确认|
|2|TIM2触发与PendSV控制；同级不互相抢占|
|3|USART2；不在IRQ格式化日志|

共享状态用保存/恢复PRIMASK的短临界区复制。控制数学在锁外，可被安全IRQ抢占。相同priority2意味着PI运行时TIM2可能等待；若因此样本不再有效仍会故障，不能把取消人工预算理解为允许无限延迟。

## 数值与保护应怎样理解

- 原始ADC为count，静态零偏是512点整数统计。名义换算`I=(raw-zero)*0.000805664 A/count`；板端显示mA，PI内部A/V/s/rad。
- 动态REF：输入ADC所对应已生效UVW占空比，输出UV等效偏移A；当前10nF/12V假设。`I控制=I名义测量-I_REF预测`，固定61.5mA扣除已删除。原始ADC保护不使用补偿值。
- Clarke：`alpha=iu, beta=(iu+2iv)/sqrt(3)`；Park：`id=alpha*cosθ+beta*sinθ, iq=-alpha*sinθ+beta*cosθ`。锁定角度/固定矢量下可出现近直流，变换本身不会制造正弦波。
- 电角计数由候选p7、正方向和机械零位7453计算；phase14用257点Flash四分之一波插值，通用double三角仍作独立oracle。候选电零位不等于正式标定。
- PI默认Kp=0.5V/A、Ki=150V/(A·s)，跟踪抗饱和增益200/s；本轮没有调参。积分只在PWM真正加载确认后采纳。
- 默认CCR848..952、动作250ms、机械±256count约5.625°；原始1500count含推算W和dq1.2A等为既有软件实验线，不是已认证硬件额定。
- 当前REF取消计算200us、250/450us处理年龄、500us提交和20us写事务等人工预算；仍必须同周期样本配对、三CCR写入不跨UEV、正确的下一UEV加载、3ms断采/30ms反馈失联、STOP/BKIN和250ms硬结束。MOE关闭不证明功率桥高阻。

## 串口读什么

115200/8N1串口传ASCII行。FW1版本/模式和P1F1准备提示不带CRC，只辅助操作；P1C1命令及P1R2状态回执、P1Z1零偏、P1D0动作头、P1D1点记录、P1E1电流/位移首次保护、P1K1 DEVICE首次拒绝使用各自CRC布局。默认40008表示+20mA，40007为旧零参考，40005/6等为历史诊断。P1D1同时保留rawUV、实际CCR、REF偏移、候选UV、id/iq及参考；推算W不是第三路独立测量。

[tools/sensor_capture.py](../tools/sensor_capture.py)处理版本/提示/通用帧，[tools/dq_report.py](../tools/dq_report.py)解析CRC动作及平台指标；[tools/test_ref_current.py](../tools/test_ref_current.py)是主机RL/REF集成入口。P1K1原因表见[电流环记录](dq_current_loop.md)，它是停机后的首次出口证据，不是额外检测。

## 目前实测到哪里

下表是用户提供的旧运行版日志分析事实，不是本次03-11-38注释版的新板测。只证明有限工况的名义反馈表现，不证明绝对电流/扭矩、正式电零位或硬件保护有效。

| 运行版本 | 已观察结果 |
|---|---|
|02-19-21 零参考|ACTION_DONE，250点；末50ms dq约-3..4mA|
|02-19-33 +20mA|ACTION_DONE、f=0，250点，约250.27ms；100..225ms平台125点iq均19.128mA、平均绝对跟踪误差1.368mA；id均-0.08mA、范围-8..4mA；无限幅，机械位移15count约0.33°|

+20mA启动瞬态曾有id81mA/iq-30mA；尾段参考1mA时iq仍13mA，说明动态滞后仍在，不能只用平台均值概括全程。PI未调参。没有完成速度/位置闭环、精密力控或绝对电流标定。下一次烧录仍由用户操作；如异常保留完整CRC日志，STOP可停，必要时先断12V。

## 实际编译文件清单

下面按当前[project_sources.json](../firmware/stm32f103/project_sources.json)列出全部C源；文件数包括第三方HAL，不能把35个编译文件当35个自研业务模块。头文件由编译依赖决定，职责见上表。startup向量/散布文件也在manifest中，但本包不修改厂商startup。

| 编译源 | 职责 |
|---|---|
|`Core/Src/main.c`|初始化和main用户循环|
|`Core/Src/system_stm32f1xx.c`|芯片系统时钟基础（厂商）|
|`Core/Src/stm32f1xx_it.c`|异常/SysTick路由|
|`board/board_io.c`|自研模块，职责见上表|
|`board/board_pwm.c`|自研模块，职责见上表|
|`board/sample_frame.c`|自研模块，职责见上表|
|`app/motor_runtime.c`|自研模块，职责见上表|
|`app/telemetry.c`|自研模块，职责见上表|
|`app/command.c`|自研模块，职责见上表|
|`board/board_uart.c`|自研模块，职责见上表|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_adc.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_adc_ex.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_spi.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c`|第三方HAL外设实现（不改）|
|`Core/Src/adc.c`|双ADC初始化|
|`Core/Src/dma.c`|DMA初始化|
|`Core/Src/gpio.c`|引脚初始化|
|`Core/Src/spi.c`|SSI外设初始化|
|`Core/Src/tim.c`|定时器初始化|
|`Core/Src/usart.c`|串口初始化|
|`Core/Src/stm32f1xx_hal_msp.c`|外设底层初始化钩子|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c`|第三方HAL外设实现（不改）|
|`Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c`|第三方HAL外设实现（不改）|
|`../../control_core/sensor_input.c`|自研模块，职责见上表|
|`../../control_core/feedback.c`|自研模块，职责见上表|
|`app/current_loop.c`|自研模块，职责见上表|
|`app/diag_trace.c`|自研模块，职责见上表|
|`../../control_core/current_control.c`|自研模块，职责见上表|
|`../../control_core/foc_math.c`|自研模块，职责见上表|

必要检查入口：`tools/test_ref_current.py`（主机）、Keil原工程Rebuild（目标）、`tools/check_dq_stack.py`（静态栈）、`tools/verify_m1.py`（依赖/入口/布局）；软件通过和硬件实测必须分别说明。
