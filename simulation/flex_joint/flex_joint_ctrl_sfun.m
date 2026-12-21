function flex_joint_ctrl_sfun(block)
% FLEX_JOINT_CTRL_SFUN Level-2 MATLAB S-Function 实现 5 种可切换离散控制模式。
% 无需 MEX 编译器，严格分离 Outputs（纯输出计算）与 Update（单拍状态递推），
% 可直接与连续 State-Space 对象在 Simulink 中做 1 ms 离散闭环逐拍验证 (< 1e-6 rad)。
% 输入端口 (5 维): [ref_rad; ref_vel_rad_s; theta_m_meas; omega_m_ideal; q_meas]
% 输出端口 (3 维): [tau_cmd_sat_Nm; q_dot_est_rad_s; tau_d_est_Nm]
% 离散工作状态 DWork(1) 长度 13:
%   1:init, 2:u_acting(刚结束拍作用于对象的力矩), 3:u_pending(下一拍将作用于对象的力矩),
%   4:thm_h, 5:omm_h, 6:q_h, 7:qd_h, 8:taum_h, 9:r_dob, 10:q_prev, 11:tm_prev, 12:nz1, 13:nz2
setup(block);
end

function setup(block)
block.NumDialogPrms = 1;
block.NumInputPorts = 1;
block.NumOutputPorts = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 5;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions = 3;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
cfg = block.DialogPrm(1).Data;
block.SampleTimes = [cfg.sampleTime, 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @DoPostPropSetup);
block.RegBlockMethod('InitializeConditions', @InitConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Update', @Update);
end

function DoPostPropSetup(block)
block.NumDworks = 1;
block.Dwork(1).Name = 'ctrlState';
block.Dwork(1).Dimensions = 13;
block.Dwork(1).DatatypeID = 0;
block.Dwork(1).Complexity = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function InitConditions(block)
block.Dwork(1).Data = zeros(13, 1);
end

function Outputs(block)
cfg = block.DialogPrm(1).Data;
u = block.InputPort(1).Data;
s = block.Dwork(1).Data;
[y, ~] = compute_step(cfg, u, s);
block.OutputPort(1).Data = y;
end

function Update(block)
cfg = block.DialogPrm(1).Data;
u = block.InputPort(1).Data;
s = block.Dwork(1).Data;
[~, s_next] = compute_step(cfg, u, s);
block.Dwork(1).Data = s_next;
end

function [y, s_next] = compute_step(cfg, u, s)
ref_rad = u(1);
ref_vel = u(2);
ym = u(3);
om_ideal = u(4);
yq = u(5);

if isfield(cfg, 'encQuantumMotor') && cfg.encQuantumMotor > 0
    ym = round(ym / cfg.encQuantumMotor) * cfg.encQuantumMotor;
end
if isfield(cfg, 'encQuantumLoad') && cfg.encQuantumLoad > 0
    yq = round(yq / cfg.encQuantumLoad) * cfg.encQuantumLoad;
end

Ts = cfg.sampleTime;
N = cfg.ratio;
Tlim = cfg.motorTorqueLimit;

initialized = (s(1) > 0.5);
u_acting = s(2);  % 刚结束区间 [k-1, k) 实际驱动连续对象的力矩命令
u_pending = s(3); % 上一拍算完、将在 [k, k+1) 生效的力矩命令

if ~initialized
    thm_h = ym; omm_h = 0.0; q_h = yq; qd_h = 0.0;
    taum_h = 0.0; r_dob = 0.0;
    q_prev = yq; tm_prev = ym;
    nz1 = 0.0; nz2 = 0.0;
    om_meas = om_ideal / N;
    if cfg.usePositionDiffForMotorSpeed
        om_meas = 0.0;
    end
    qd_diff = 0.0;
else
    thm_h = s(4); omm_h = s(5); q_h = s(6); qd_h = s(7);
    taum_h = s(8); r_dob = s(9);
    q_prev = s(10); tm_prev = s(11);
    nz1 = s(12); nz2 = s(13);

    % 1) 广义动量与一阶力矩内环预测（严格使用刚作用于对象 [k-1, k) 的 u_acting）
    p_prev = N * cfg.motorInertia * omm_h + cfg.jlDob * qd_h;
    taum_prev = taum_h;
    taum_h = cfg.aTau * taum_h + (1.0 - cfg.aTau) * u_acting;

    % 2) 双编码器稳态卡尔曼速度观测器
    thm_p = thm_h + Ts * omm_h;
    im = ym - thm_p;
    thm_h = thm_p + cfg.kmPos * im;
    omm_h = omm_h + cfg.kmVel * im;

    q_p = q_h + Ts * qd_h;
    iq = yq - q_p;
    q_h = q_p + cfg.kqPos * iq;
    qd_h = qd_h + cfg.kqVel * iq;

    % 3) 广义动量扰动观测器 (GMDOB)
    p_curr = N * cfg.motorInertia * omm_h + cfg.jlDob * qd_h;
    d_raw = N * 0.5 * (taum_prev + taum_h) - N * cfg.motorFriction * omm_h ...
            - cfg.loadFriction * qd_h - (p_curr - p_prev) / Ts;
    r_dob = cfg.aDob * r_dob + (1.0 - cfg.aDob) * d_raw;

    % 传统差分测速（用于基线与噪声失效对照）
    if cfg.usePositionDiffForMotorSpeed
        om_meas = (ym - tm_prev) / (N * Ts);
    else
        om_meas = om_ideal / N;
    end
    qd_diff = (yq - q_prev) / Ts;
end

mode = cfg.mode;
q_prev = yq;
tm_prev = ym;

if mode == 0
    u_req = (cfg.kp * (ref_rad - ym / N) - cfg.kd * om_meas) / N;
    qd_out = om_meas;
elseif mode == 1
    u_req = (cfg.kp * (ref_rad - yq) - cfg.kd * om_meas) / N;
    qd_out = qd_diff;
elseif mode == 2
    u_req = (cfg.kp * (ref_rad - yq) - cfg.kd * om_meas - cfg.activeDampingBaseline * qd_diff) / N;
    qd_out = qd_diff;
elseif mode == 3
    ep = ref_rad - yq;
    ep_f = cfg.notchB(1) * ep + nz1;
    nz1 = cfg.notchB(2) * ep - cfg.notchA(2) * ep_f + nz2;
    nz2 = cfg.notchB(3) * ep - cfg.notchA(3) * ep_f;
    u_req = (cfg.kp * ep_f - cfg.kd * om_meas) / N;
    qd_out = qd_diff;
else
    d_comp = min(max(r_dob, -cfg.dobLimitNm), cfg.dobLimitNm);
    u_req = (cfg.kp * (ref_rad - q_h) - cfg.kd * (omm_h / N - ref_vel) ...
             - cfg.activeDampingObs * (qd_h - ref_vel) + d_comp) / N;
    qd_out = qd_h;
end

u_sat = min(max(u_req, -Tlim), Tlim);

% 移位流水线：u_pending 即将驱动下一区间 [k, k+1)，u_sat 经 Unit Delay 将在 [k+1, k+2) 生效
s_next = zeros(13, 1);
s_next(1) = 1.0;
s_next(2) = u_pending;
s_next(3) = u_sat;
s_next(4) = thm_h; s_next(5) = omm_h; s_next(6) = q_h; s_next(7) = qd_h;
s_next(8) = taum_h; s_next(9) = r_dob; s_next(10) = q_prev; s_next(11) = tm_prev;
s_next(12) = nz1; s_next(13) = nz2;

y = [u_sat; qd_out; r_dob];
end
