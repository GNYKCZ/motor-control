function p = flex_joint_parameters()
% FLEX_JOINT_PARAMETERS 名义双惯量柔性关节与非理想硬件仿真参数（全部 SI 单位）。
% 保留原 Issue #2 S2 基线全部物理参数不变，以便与历史 4.42°→0.27° 基线严格对齐；
% 同时显式列出量化、噪声、摩擦、饱和及升级控制器名义参数。

% --- 机械与电气内环物理参数（与原 joint_baseline_parameters.m 严格一致） ---
p.ratio = 8.0;                  % 减速比 N = omega_m / q_dot
p.motorInertia = 1.6e-5;        % 电机侧惯量 Jm [kg*m^2]
p.loadInertia = 3.2e-3;         % 输出侧负载惯量 Jl [kg*m^2]
p.stiffness = 6.0;              % 折算到输出端的传动刚度 Ks [N*m/rad]
p.shaftDamping = 0.006;         % 折算到输出端的传动内阻尼 Ds [N*m*s/rad]
p.motorFriction = 8.0e-6;       % 电机侧黏性摩擦 bm [N*m*s/rad]
p.loadFriction = 0.008;         % 输出侧黏性摩擦 bl [N*m*s/rad]
p.torqueBandwidthHz = 40.0;     % 简化电流/力矩内环一阶带宽 [Hz]
p.motorTorqueLimit = 0.18;      % 电机侧力矩硬限幅 [N*m] (输出侧等效 ±1.44 N*m)

% --- 原 S2 基准控制器参数 ---
p.kp = 5.0;                     % 输出侧等效位置刚度 [N*m/rad]
p.kd = 0.17;                    % 折算到输出侧的电机速度阻尼 [N*m*s/rad]
p.activeDampingBaseline = 0.175;% S2 按最大极点模最小选定的输出侧主动阻尼 [N*m*s/rad]

% --- 采样、延迟与积分设置 ---
p.sampleTime = 0.001;           % 离散控制周期 Ts = 1 ms (1 kHz)
p.solverStep = 0.00025;         % 连续对象 RK4 积分步长 250 us
p.stopTime = 2.0;               % 仿真时长 [s]
p.stepTime = 0.1;               % 名义阶跃时刻 [s]
p.stepRad = deg2rad(8.0);       % 名义阶跃幅值 8 deg [rad]
p.loadTime = 0.8;               % 名义外扰加载时刻 [s]
p.loadTorque = 0.12;            % 输出侧反向阶跃扰动力矩 [N*m]

% --- 非理想硬件压力测试参数 ---
p.encoderBits14 = 14;           % 14 位磁编码器 (如 MT6701, 16384 counts/rev)
p.encoderBits17 = 17;           % 17 位工业绝对值编码器 (131072 counts/rev)
p.encoderNoiseLsb = 0.5;        % 测量高斯噪声标准差（以 14-bit LSB 计）
p.coulombLoadNm = 0.04;         % 输出侧库仑摩擦幅值 [N*m]
p.coulombVelScale = 0.02;       % tanh 光滑过渡速度尺度 [rad/s]
p.largeStepRad = deg2rad(45.0); % 大角度饱和测试阶跃 45 deg [rad]

% --- 升级控制器参数（全部在名义工况整定后冻结，不在失配工况重调） ---
% 1) 预畸变 Tustin 陷波器（作用于外环位置误差支路，保留电机侧同位阻尼）
p.notchFreqHz = 6.14;           % 对准双编码器名义闭环谐振峰 [Hz]
p.notchZetaZ = 0.08;            % 分子阻尼比（决定陷波深度）
p.notchZetaP = 0.30;            % 分母阻尼比（决定陷波宽度）

% 2) 双编码器稳态离散卡尔曼速度观测器 + 广义动量扰动观测器 (GMDOB) + 主动阻尼
p.kalmanMotorAccStd = 300.0;    % 电机轴过程加速度标准差 [rad/s^2]
p.kalmanLoadAccStd = 120.0;     % 输出轴过程加速度标准差 [rad/s^2]
p.activeDampingObs = 0.180;     % 输出侧主动阻尼增益 [N*m*s/rad]
p.dobCutoffHz = 1.2;            % GMDOB 一阶 Q 滤波器截止频率 [Hz]
p.dobInertiaScale = 1.20;       % GMDOB 稳健名义惯量系数 (防止低惯量失配正反馈)
p.dobLimitNm = 0.75 * p.ratio * p.motorTorqueLimit; % 输出侧扰动补偿限幅 [N*m]
p.slewLimitNmPerTick = 0.0;     % 默认关闭斜率限幅（测试安全限幅时可单独启用）
end
