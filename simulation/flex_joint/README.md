# 双编码器柔性关节伺服 MBD 升级仿真（Issue #2 深化）

本目录在严格保留原有双惯量 S2 基线物理参数（`N=8, Jm=1.6e-5 kg·m², Jl=3.2e-3 kg·m², Ks=6 N·m/rad, Ds=0.006 N·m·s/rad, 40 Hz 一阶力矩内环, ±0.18 N·m 限幅, 1 ms ZOH + 1 拍延迟`）的前提下，围绕真实嵌入式落地痛点完成三层升级：

1. **非理想硬件约束**：加入 14/17 位编码器量化与测量噪声（20 固定种子 Monte Carlo）、45° 大阶跃力矩饱和、输出侧库仑摩擦（0.04 N·m）及 20° 光滑 S 曲线轨迹。
2. **算法对照与鲁棒设计**：
   - `MOTOR_PD`（单编码器基线）
   - `DUAL_PD`（双编码器基线：名义超调 4.42°、$M_s = 6.65$、$\text{PM} = 11.7^\circ$）
   - `DUAL_AD`（原 S2 后向差分主动阻尼 $B = 0.175$：阶跃超调 0.27°，但 2 Hz 正弦退化至 1.99°、受载静差 1.38°、14 位量化抖振大）
   - `DUAL_NOTCH`（外环预畸变 Tustin DF2T 陷波器，对准 6.14 Hz 闭环谐振峰，刚度/惯量漂移时性能退化）
   - `DUAL_OBS_AD_DOB`（升级主方案：双编码器 2 态稳态离散卡尔曼速度观测器 + 参考速度前馈主动阻尼 $B = 0.185$ + 传动刚度无关的广义动量扰动观测器 GMDOB，$f_q = 2.0\text{ Hz}$，采用饱和后实际施加力矩 $u_{\text{sat}}$ 防积分饱和）
3. **频域与多维鲁棒验证**：
   - 输出开环 Bode 裕度（GM/PM）与灵敏度峰值 $M_s$；
   - 在 $J_l \in [0.5\times, 2.5\times] \times K_s \in [0.6\times, 1.4\times]$ 的 **49 点二维失配网格**下验证严格稳定；
   - 导出黄金轨迹 `golden_obs_ad_dob.csv` 供 `control_core/flex_joint_ctrl.c`（`float` 与 `Q20` 定点）和 STM32F103 PIL 逐拍对照。

## 复现命令

```powershell
# MATLAB / Simulink 主入口（需 MATLAB R2024b；若含 Simulink 自动跑 .slx 逐拍 < 1e-6 rad 核验）
matlab -batch "addpath('simulation/flex_joint'); run_flex_joint_upgrade();"

# 独立 Python/SciPy 交叉核验与出图（CI 云端同样运行）
python simulation/flex_joint/python_flex_oracle.py --out-dir build/flex-joint-upgrade
```
