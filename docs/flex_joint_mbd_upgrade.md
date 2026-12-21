# 双编码器柔性关节伺服 MBD 升级与 STM32 实时控制核报告（Refs #2）

本文档记录 `feat/flex-joint-mbd-sil-pil` 分支在既有 `issue-2-joint-baseline`（S2 双惯量主动阻尼基线）上的工程升级、架构设计、云端 CI 验证与本地复跑证据边界。

## 1. 升级动机与问题闭环

原 S2 双编码器主动阻尼基线在名义无噪未饱和工况下将 8° 阶跃超调由 **4.42° 降至 0.27°**、1.5 倍负载惯量超调由 **5.16° 降至 0.39°**，但存在五项真实嵌入式落地痛点：

1. **连续轨迹退化**：绝对负载速度阻尼 $-B\dot{q}$ 引入额外粘滞阻力，导致 2 Hz 正弦跟踪误差由 **1.27° 恶化至 1.99°**。
2. **受载静差未消除**：纯 PD 架构在 0.12 N·m 外扰下仍留有 **1.38°** 稳态输出误差。
3. **直接差分遇编码器量化失效**：14 位编码器（0.3835 mrad/count）在 1 ms 下直接差分产生 0.383 rad/s 台阶，力矩指令高频抖振严重。
4. **缺少饱和、摩擦与多维鲁棒验证**：原九组测试均未触发 ±0.18 N·m 限幅，且缺少频域裕度（GM/PM/$M_s$）与 $(J_l \times K_s)$ 二维失配边界及陷波器对照。
5. **未打通 MBD → 嵌入式 C99 → STM32 实时落地**：仅有 MATLAB/Simulink 脚本，无硬件无关 C99 控制核、无定点优化、无 GTest/SIL 及 MCU PIL 架构。

## 2. 升级控制架构（`DUAL_OBS_AD_DOB`）

沿用原物理参数（`N=8, Jm=1.6e-5 kg·m², Jl=3.2e-3 kg·m², Ks=6 N·m/rad, Ds=0.006 N·m·s/rad, 40 Hz 内环, ±0.18 N·m, Ts=1 ms + 1 拍延迟`），全部参数在名义工况冻结，不在失配工况重调：

- **双编码器稳态离散卡尔曼速度观测器**：分别对电机侧（$q_{\text{acc},m} = 1200\text{ rad/s}^2$）和输出侧（$q_{\text{acc},q} = 70\text{ rad/s}^2$）按 14 位编码器量化方差求解 DARE 稳态增益，实现无显著相位滞后的低噪速度估计 $(\hat{\dot{\theta}}_m, \hat{\dot{q}})$。
- **参考速度前馈主动阻尼**：采用 $-k_d(\hat{\dot{\theta}}_m/N - \dot{q}_{\text{ref}}) - B_{\text{obs}}(\hat{\dot{q}} - \dot{q}_{\text{ref}})$（$B_{\text{obs}} = 0.185\text{ N}\cdot\text{m}\cdot\text{s}/\text{rad}$），既保留阶跃抑振能力又消除连续运动粘滞拖尾。
- **传动刚度无关的广义动量扰动观测器（GMDOB）**：利用耦合系统总广义动量 $p = N J_m \hat{\dot{\theta}}_m + J_{l,\text{dob}} \hat{\dot{q}}$（$J_{l,\text{dob}} = 1.2 J_{l,\text{nom}}$，$Q$ 滤波器截止 $f_q = 2.0\text{ Hz}$），将未知传动刚度 $K_s$ 与内阻尼 $D_s$ 作为内力精确消去；一阶执行器状态 $\hat{\tau}_m$ 严格由**饱和后且经因果一拍对齐的真实作用力矩 $u_{\text{acting}}$** 驱动，从根源避免大阶跃饱和积分发散。
- **预畸变 Tustin DF2T 陷波对照（`DUAL_NOTCH`）**：对准双编码器闭环谐振峰 6.14 Hz（$\zeta_z = 0.08, \zeta_p = 0.30$）作用于外环位置误差支路，用于量化固定陷波在 $(J_l \times K_s)$ 失配下的退化边界。

## 3. 软件架构与新增模块

| 路径 | 职责 |
|---|---|
| `control_core/flex_joint_ctrl.{h,c}` | 纯 C99 无堆分配控制核，提供 IEEE-754 `float` 与纯整数 `Q20` 定点双后端（Cortex-M3 热路径零软浮点/零除法），内置 `IDLE/READY/RUN/FAULT` 锁存状态机、NaN/Inf 限幅前拦截、单拍跳变与断连序号检测、可选斜率限幅 |
| `control_core/flex_pil_protocol.{h,c}` | 显式小端字节序（零结构体强转 UB）的 30B/32B 二进制 CRC-16/CCITT-FALSE 协议及流式滑窗解码器 |
| `simulation/flex_joint/` | MATLAB/Simulink 升级套件（含 Level-2 S-Function 与 `.slx` 构建脚本）及独立 Python/SciPy 交叉验证器与绘图脚本 |
| `tests/flex_joint/` | CMake + GoogleTest 17 组 SIL 与协议测试（支持 GCC/Clang + ASan/UBSan） |
| `firmware/stm32f103_flex_pil/` | 独立 STM32F103C8 裸机 PIL + `DWT->CYCCNT` 1 kHz WCET 与 `0xA5A5A5A5` 栈水印压测固件（沿用 USART2 PA2/PA3，不动原 Keil M1 工程） |
| `tools/flex_pil_host.py` | PC 端 PIL 闭环工具（支持 `--sim-mcu-lib` 主机协议环回和 `--port COMx` 实板串口 PIL） |
| `.github/workflows/flex-joint-ci.yml` | 4-Job GitHub Actions 云端流水线（C99/GTest+ASan/UBSan、ARM-GCC 交叉编译与 Q20 纯整数反汇编审计、Python Oracle+C 逐拍对齐、MATLAB 云端运行） |

## 4. 验证口径与证据边界（严格区分各层证据）

1. **MATLAB/Simulink 与 Python Oracle 仿真证据**：由 GitHub Actions 云端与本地 MATLAB R2024b 复跑确认，覆盖基线复现、5 模式消融、Bode/$M_s$、49 点二维失配网格与 Simulink `< 1e-6 rad` 逐拍对齐。
2. **C99 SIL（`float` & `Q20`）主机证据**：GCC/Clang + ASan/UBSan + GTest + Python `ctypes` 交叉对齐与二进制 PIL 协议环回。
3. **STM32F103C8 交叉编译与静态资源证据**：`arm-none-eabi-gcc -Werror -pedantic -fstack-usage` 零警告通过，检查 Flash ≤ 64 KiB、静态 RAM ≤ 18 KiB（预留 2 KiB 栈），并通过 `objdump` 反汇编验证 `flex_joint_step_q20_raw` 零软浮点库调用。
4. **STM32F103C8 实板 PIL 与 DWT 计时**：`NOT RUN`（未烧录至物理开发板；用户自行烧录 `stm32f103_flex_pil.hex` 后运行 `tools/flex_pil_host.py --port COMx` 即可补齐板端实测 WCET 与栈水位证据）。
