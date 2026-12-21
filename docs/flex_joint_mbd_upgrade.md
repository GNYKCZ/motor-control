# 双编码器柔性关节伺服 MBD 升级与 STM32 实时控制核报告（Refs #2）

本文档记录 `feat/flex-joint-mbd-sil-pil` 分支在既有 `issue-2-joint-baseline`（S2 双惯量主动阻尼基线）上的工程升级、架构设计、GitHub Actions 云端 CI 实测证据、本地 MATLAB R2024b + Simulink 复跑结果以及实板 PIL 边界。

## 1. 升级动机与问题闭环

原 S2 双编码器主动阻尼基线在名义无噪未饱和工况下将 8° 阶跃超调由 **4.42° 降至 0.27°**、1.5 倍负载惯量超调由 **5.16° 降至 0.39°**，但存在五项真实嵌入式落地痛点：

1. **连续轨迹退化**：绝对负载速度阻尼 $-B\dot{q}$ 引入额外粘滞阻力，导致 2 Hz / 4° 正弦跟踪 RMS 误差由 **1.28° 恶化至 2.00°**。
2. **受载静差未消除**：纯 PD 架构在 0.12 N·m 外扰下仍留有 **1.38°** 稳态输出误差。
3. **直接差分遇编码器量化失效**：14 位编码器（0.3835 mrad/count）在 1 ms 下直接差分叠加 0.5 LSB 噪声，使保持态力矩指令抖振 $\Delta u_{\text{rms}}$ 高达 **12.30 mN·m**。
4. **缺少饱和、摩擦与多维鲁棒验证**：原基线测试未触发 ±0.18 N·m 限幅，且缺少频域裕度（GM/PM/$M_s$）、$(J_l \times K_s)$ 二维失配边界及陷波器对照。
5. **未打通 MBD → 嵌入式 C99 → STM32 实时落地**：缺少硬件无关 C99 控制核、无 FPU 定点实现、GTest/ASan/UBSan SIL 回归及 STM32F103C8 PIL 框架。

## 2. 升级控制架构（`DUAL_OBS_AD_DOB`）

沿用原物理参数（`N=8, Jm=1.6e-5 kg·m², Jl=3.2e-3 kg·m², Ks=6 N·m/rad, Ds=0.006 N·m·s/rad, 40 Hz 内环, ±0.18 N·m, Ts=1 ms + 1 拍延迟`，名义反谐振 `6.89 Hz`、谐振 `14.00 Hz`），全部控制参数在名义工况整定后冻结，不在失配工况重调：

- **双编码器稳态离散卡尔曼速度观测器**：分别对电机侧（$q_{\text{acc},m} = 300\text{ rad/s}^2 \Rightarrow k_{m,p}=0.857209,\ k_{m,v}=774.075\text{ s}^{-1}$）和输出侧（$q_{\text{acc},q} = 120\text{ rad/s}^2 \Rightarrow k_{q,p}=0.716133,\ k_{q,v}=436.567\text{ s}^{-1}$）按 14 位编码器量化方差求解 DARE 稳态增益，实现低相移、低噪双轴速度估计 $(\hat{\dot{\theta}}_m, \hat{\dot{q}})$。
- **参考速度前馈主动阻尼**：采用 $-k_d(\hat{\dot{\theta}}_m/N - \dot{q}_{\text{ref}}) - B_{\text{obs}}(\hat{\dot{q}} - \dot{q}_{\text{ref}})$（$B_{\text{obs}} = 0.180\text{ N}\cdot\text{m}\cdot\text{s}/\text{rad}$），既保留阶跃抑振能力又消除连续轨迹粘滞拖尾。
- **传动刚度无关的广义动量扰动观测器（GMDOB）**：利用耦合系统总广义动量 $p = N J_m \hat{\dot{\theta}}_m + J_{l,\text{dob}} \hat{\dot{q}}$（$J_{l,\text{dob}} = 1.2 J_{l,\text{nom}}$，$Q$ 滤波器截止 $f_q = 1.2\text{ Hz}$，$a_{\text{dob}} = 0.992489$），将未知传动刚度 $K_s$ 与内阻尼 $D_s$ 作为内力精确消去；一阶执行器状态 $\hat{\tau}_m$ 严格由**饱和后且经因果一拍对齐的真实作用力矩 $u_{\text{acting}}$** 驱动，天然具备抗饱和（anti-windup）能力。
- **预畸变 Tustin DF2T 陷波对照（`DUAL_NOTCH`）**：对准双编码器闭环谐振峰 6.14 Hz（$\zeta_z = 0.08, \zeta_p = 0.30$）作用于外环位置误差支路，用于量化固定陷波在 $(J_l \times K_s)$ 失配下的退化边界。

## 3. 软件架构与新增模块

| 路径 | 职责 |
|---|---|
| `control_core/flex_joint_ctrl.{h,c}` | 纯 C99 无堆分配控制核，提供 IEEE-754 `float` 与纯整数 `Q20` 定点双后端（Cortex-M3 热路径零软浮点/零除法），内置 `IDLE/READY/RUN/FAULT` 锁存状态机、NaN/Inf 限幅前拦截、单拍跳变与断连序号检测、可选斜率限幅 |
| `control_core/flex_pil_protocol.{h,c}` | 显式小端字节序（零结构体强转 UB）的 30B/32B 二进制 CRC-16/CCITT-FALSE 协议及流式滑窗解码器 |
| `simulation/flex_joint/` | MATLAB/Simulink 升级套件（含 `Outputs`/`Update` 严格分离的 Level-2 S-Function 与 `.slx` 构建脚本）及独立 Python/SciPy 交叉验证器与绘图脚本 |
| `tests/flex_joint/` | CMake + GoogleTest 17 组 SIL 与协议测试（支持 GCC/Clang + ASan/UBSan） |
| `firmware/stm32f103_flex_pil/` | 独立 STM32F103C8 裸机 PIL + `DWT->CYCCNT` 1 kHz WCET 与 `0xA5A5A5A5` 栈水印压测固件（自包含 RM0008/Cortex-M3 寄存器头，沿用 USART2 PA2/PA3，不动原 Keil M1 工程） |
| `tools/flex_pil_host.py` | PC 端 PIL 闭环工具（支持 `--sim-mcu-lib` 主机协议环回和 `--port COMx` 实板串口 PIL） |
| `.github/workflows/flex-joint-ci.yml` | 4-Job（5 矩阵）GitHub Actions 云端流水线（GCC/Clang SIL+ASan/UBSan、ARM-GCC 交叉编译与 Q20 反汇编审计、Python Oracle+C 逐拍对齐、MATLAB 云端运行） |

## 4. 实测性能对照（云端与本地双复现）

### 4.1 频域稳定性裕度（精确 ZOH 离散闭环线性化）

| 控制器 | 最大极点模 $\rho_{\max}$ | 灵敏度峰值 $M_s$ | 相位裕度 PM (°) | 幅值裕度 GM (dB) |
|---|---:|---:|---:|---:|
| `MOTOR_PD` | 0.9914 | 1.62 | 43.9 | 20.88 |
| `DUAL_PD` | 0.9975 | 5.68 | 14.0 | 2.11 |
| `DUAL_AD` (原 S2) | 0.9928 | 1.87 | 43.8 | 7.64 |
| `DUAL_NOTCH` (6.14 Hz) | 0.9984 | 4.26 | 13.6 | 12.90 |
| **`DUAL_OBS_AD_DOB`** | **0.9931** | **1.91** | **42.8** | **7.28** |

### 4.2 五模式多工况时域公平消融（MATLAB R2024b & Python Oracle 一致）

| 指标 | `MOTOR_PD` | `DUAL_PD` | `DUAL_AD` (原 S2) | `DUAL_NOTCH` | **`DUAL_OBS_AD_DOB`** |
|---|---:|---:|---:|---:|---:|
| 名义 8° 阶跃超调 (°) | 3.01 | 4.42 | 0.27 | 3.44 | **0.25** |
| 0.12 N·m 外扰稳态误差 (°) | 2.52 | 1.36 | 1.38 | 1.38 | **0.0008** |
| 1.5× 负载惯量超调 / 静差 (°) | 3.69 / 2.52 | 5.16 / 1.36 | 0.39 / 1.38 | 5.37 / 1.62 | **0.42 / 0.0009** |
| 2 Hz / 4° 正弦跟踪 RMS (°) | 1.53 | 1.28 | 2.00 | 1.43 | **0.31** |
| 20° S 曲线轨迹 RMS (°) | 2.06 | 1.19 | 1.17 | 1.25 | **0.34** |
| 45° 饱和 + 0.04 N·m 摩擦超调 / 静差 (°) | 15.50 / 2.51 | 23.15 / 1.41 | 0.45 / 1.32 | 21.02 / 1.36 | **0.37 / -0.14** |
| 14-bit + 0.5 LSB 保持态抖振 $\Delta u_{\text{rms}}$ (mN·m) | 1.46 | 1.46 | 12.30 | 1.46 | **4.14** (-66.3%) |
| 49 点二维失配网格 ($J_l \in [0.5,2.5]\times, K_s \in [0.6,1.4]\times$) | — | — | 49 / 49 (静差 1.38°) | 15 / 49 (失稳) | **49 / 49 (最差静差 0.054°)** |

## 5. 各层验证证据与边界（严格分层，不混写）

1. **MATLAB / Simulink 与 Python Oracle 仿真证据（已通过）**：
   - GitHub Actions `MATLAB Cloud Verification` 与 `Python Oracle` 全绿通过。
   - 本地 **MATLAB R2024b (`24.2.0.2712019`) + Simulink**（连续 `ode4` 250 μs + Level-2 S-Function + Unit Delay）逐拍对齐实测：
     - `DUAL_AD`: $\max |q_{\text{Simulink}} - q_{\text{ZOH}}| = 7.170 \times 10^{-10}\text{ rad}$
     - `DUAL_OBS_AD_DOB`: $\max |q_{\text{Simulink}} - q_{\text{ZOH}}| = 1.308 \times 10^{-10}\text{ rad}$
2. **C99 SIL（`float32` & `Q20`）与二进制 PIL 协议环回证据（已通过）**：
   - GitHub Actions 上 **GCC 与 Clang + ASan/UBSan** 双编译器 17/17 组 GTest 全绿零告警。
   - 开环黄金轨迹 `ctypes` 对齐：
     - `float32`: $\max|\Delta u| = 6.72 \times 10^{-7}\text{ N}\cdot\text{m}$，$\max|\Delta \hat{\tau}_d| = 8.04 \times 10^{-7}\text{ N}\cdot\text{m}$
     - `Q20` 纯整数: $\max|\Delta u| = 2.61 \times 10^{-5}\text{ N}\cdot\text{m}$，$\max|\Delta \hat{\tau}_d| = 8.40 \times 10^{-5}\text{ N}\cdot\text{m}$
   - `tools/flex_pil_host.py --sim-mcu-lib` 2001 拍闭环 CRC-16 协议环回：
     - `float32`: $\max|\Delta q| = 1.40 \times 10^{-7}\text{ rad}$，$\max|\Delta u| = 6.12 \times 10^{-7}\text{ N}\cdot\text{m}$
     - `Q20` 纯整数: $\max|\Delta q| = 1.30 \times 10^{-5}\text{ rad}$，$\max|\Delta u| = 3.19 \times 10^{-5}\text{ N}\cdot\text{m}$
3. **STM32F103C8 裸机交叉编译与静态资源审计证据（已通过）**：
   - 工具链：`arm-none-eabi-gcc 14.2.1`（`-mcpu=cortex-m3 -mthumb -mfloat-abi=soft -O2 -Wall -Wextra -Werror -pedantic -fstack-usage`）零警告编出 `.elf/.hex/.bin`。
   - 实测资源占用：**Flash = 18,776 / 65,536 B（28.6%）**，**静态 RAM = 684 / 18,432 B**（含 2,048 B 预留栈共 **2,732 / 20,480 B = 13.3%**）。
   - 静态栈深（`.su`）：`flex_joint_step_q20_raw` **72 B**、`flex_joint_step_q20` **96 B**、`flex_joint_step_f32` **112 B**、`bench_tim2_tick`（TIM2 1 kHz ISR）**88 B**、`USART2_IRQHandler` **4 B**、`main` **368 B**。
   - 反汇编审计：`arm-none-eabi-objdump -d` 确认 `flex_joint_step_q20_raw` 含 **0 次软浮点或 64 位除法库调用**。
4. **STM32F103C8 实板 PIL 与 `DWT->CYCCNT` 计时**：**`NOT RUN`**（遵循仓库约束未烧录物理开发板；用户自行将云端产物 `stm32f103_flex_pil.hex` 烧录至开发板并运行 `python tools/flex_pil_host.py --port COMx --baud 230400` 即可获得板端实测 WCET 与栈水印峰值）。
