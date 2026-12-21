function v = flex_joint_variables(p, opts)
% FLEX_JOINT_VARIABLES 构建双惯量连续/ZOH离散模型、稳态卡尔曼观测器增益与 Tustin 陷波系数。
% 不依赖 Control System Toolbox：矩阵指数用内置 expm，DARE 用稳健黎卡提迭代求解。

if nargin < 2
    opts = struct();
end
Jl = get_opt(opts, 'loadInertia', p.loadInertia);
Ks = get_opt(opts, 'stiffness', p.stiffness);
Ds = get_opt(opts, 'shaftDamping', p.shaftDamping);

N = p.ratio;
Jm = p.motorInertia;
fm = p.motorFriction;
fl = p.loadFriction;
w = 2 * pi * p.torqueBandwidthHz;
Ts = p.sampleTime;

% 连续 5 状态: [theta_m; omega_m; q; q_dot; tau_m]
% 输入 2 维: [tau_cmd (电机侧, N*m); tau_load (输出侧反向外扰, N*m)]
v.plantA = [
    0,              1,                     0,        0,              0;
   -Ks/(N^2*Jm),   -(fm + Ds/N^2)/Jm,      Ks/(N*Jm), Ds/(N*Jm),     1/Jm;
    0,              0,                     0,        1,              0;
    Ks/(N*Jl),      Ds/(N*Jl),            -Ks/Jl,   -(fl + Ds)/Jl,   0;
    0,              0,                     0,        0,             -w];
v.plantB = [0, 0; 0, 0; 0, 0; 0, -1/Jl; w, 0];

% 精确 ZOH 离散化（与连续常值输入积分严格等价）
M = zeros(7, 7);
M(1:5, 1:5) = v.plantA;
M(1:5, 6:7) = v.plantB;
E = expm(M * Ts);
v.Phi = E(1:5, 1:5);
v.Gu = E(1:5, 6);
v.Gd = E(1:5, 7);

% 解析无阻尼特征频率（反谐振与谐振）
v.antiResonanceHz = sqrt(Ks / Jl) / (2 * pi);
v.resonanceHz = sqrt(Ks * (1 / (N^2 * Jm) + 1 / Jl)) / (2 * pi);

% 预畸变 Tustin DF2T 陷波滤波器系数（基于名义参数冻结）
wa = (2 / Ts) * tan(pi * p.notchFreqHz * Ts);
Kt = 2 / Ts;
zz = p.notchZetaZ;
zp = p.notchZetaP;
b0 = Kt^2 + 2*zz*wa*Kt + wa^2;
b1 = 2*(wa^2 - Kt^2);
b2 = Kt^2 - 2*zz*wa*Kt + wa^2;
a0 = Kt^2 + 2*zp*wa*Kt + wa^2;
a1 = 2*(wa^2 - Kt^2);
a2 = Kt^2 - 2*zp*wa*Kt + wa^2;
v.notchB = [b0, b1, b2] / a0;
v.notchA = [1.0, a1/a0, a2/a0];

% 双编码器 2 态稳态离散卡尔曼观测器增益（按 14-bit 量化 + 0.25 LSB 噪声基准求解）
q14 = 2 * pi / (2^p.encoderBits14);
r14 = (q14^2) / 12.0 + (0.25 * q14)^2;
[v.kmPos, v.kmVel] = solve_ab_kalman(r14, p.kalmanMotorAccStd, Ts);
[v.kqPos, v.kqVel] = solve_ab_kalman(r14, p.kalmanLoadAccStd, Ts);

% GMDOB 离散系数
v.aTau = exp(-w * Ts);
v.aDob = exp(-2 * pi * p.dobCutoffHz * Ts);
v.jlDob = p.dobInertiaScale * p.loadInertia;
end

function [kp_gain, kv_gain] = solve_ab_kalman(r_var, q_acc_std, Ts)
F = [1.0, Ts; 0.0, 1.0];
G = [0.5 * Ts^2; Ts];
Q = (q_acc_std^2) * (G * G.');
H = [1.0, 0.0];
P = eye(2);
for iter = 1:2000
    S = H * P * H.' + r_var;
    K = (P * H.') / S;
    P_upd = (eye(2) - K * H) * P * (eye(2) - K * H).' + K * r_var * K.';
    P_next = F * P_upd * F.' + Q;
    if max(abs(P_next(:) - P(:))) < 1e-15
        P = P_next;
        break;
    end
    P = P_next;
end
K = (P * H.') / (H * P * H.' + r_var);
kp_gain = K(1);
kv_gain = K(2);
end

function val = get_opt(s, name, defaultVal)
if isfield(s, name)
    val = s.(name);
else
    val = defaultVal;
end
end
