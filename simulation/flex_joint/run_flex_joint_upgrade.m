function report = run_flex_joint_upgrade(outDir)
% RUN_FLEX_JOINT_UPGRADE 柔性关节双编码器伺服升级全套验证入口（MATLAB / Simulink）。
% 包含：
%   1) 原 S2 基线严格复现 + 精确 ZOH 与 Simulink 逐拍对照 (< 1e-6 rad)
%   2) 五种控制器公平消融（名义阶跃+外扰、1.5x 惯量、2 Hz 正弦、45° 饱和+库仑摩擦、14-bit 量化+噪声）
%   3) 频域开环 Bode 裕度（GM/PM）与灵敏度峰值 Ms
%   4) 49 点二维参数失配网格 (Jl in [0.5x, 2.5x] x Ks in [0.6x, 1.4x])
%   5) 导出黄金 SIL 轨迹 CSV 供 C99 控制核及 STM32 PIL 逐拍比对

root = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(root));
if nargin < 1 || isempty(outDir)
    outDir = fullfile(repoRoot, 'build', 'flex-joint-upgrade');
end
if ~isfolder(outDir)
    mkdir(outDir);
end

p = flex_joint_parameters();
vNom = flex_joint_variables(p);

fprintf('=== Flexible Joint MBD Upgrade Suite ===\n');
fprintf('MATLAB: %s | Nominal f_ar=%.2f Hz, f_r=%.2f Hz\n', ...
    version, vNom.antiResonanceHz, vNom.resonanceHz);
fprintf('Kalman gains: km=[%.6f, %.3f], kq=[%.6f, %.3f]\n', ...
    vNom.kmPos, vNom.kmVel, vNom.kqPos, vNom.kqVel);

modeNames = ["MOTOR_PD", "DUAL_PD", "DUAL_AD", "DUAL_NOTCH", "DUAL_OBS_AD_DOB"];
modeIds   = [0, 1, 2, 3, 4];

% --- 1. 精确 ZOH 闭环极点与频域裕度 (PM / GM / Ms) ---
freqRows = table();
for idx = 1:numel(modeIds)
    m = modeIds(idx);
    [rho, Ms, pm, gm] = compute_loop_margins(p, vNom, m);
    freqRows = [freqRows; table(modeNames(idx), rho, Ms, pm, gm, ...
        'VariableNames', {'Controller','MaxPoleRadius','SensitivityMs','PhaseMargin_deg','GainMargin_dB'})];
end
disp(freqRows);
writetable(freqRows, fullfile(outDir, 'frequency_margins.csv'));

% --- 2. 五模式多工况时域公平消融 ---
q14 = 2 * pi / (2^p.encoderBits14);
metrics = table();
goldenScenarios = struct();

for idx = 1:numel(modeIds)
    m = modeIds(idx);
    name = modeNames(idx);

    % S1: 名义 8° 阶跃 + 0.8 s 施加 0.12 N*m 外扰
    r1 = sim_discrete_plant(p, vNom, m, 'nominal_step', struct());
    metrics = [metrics; score_run(r1, p, "Nominal_8deg_Load", name)];

    % S2: 1.5x 负载惯量阶跃 + 外扰
    v15 = flex_joint_variables(p, struct('loadInertia', 1.5 * p.loadInertia));
    r2 = sim_discrete_plant(p, v15, m, 'nominal_step', struct());
    metrics = [metrics; score_run(r2, p, "Inertia_1p5x_Load", name)];

    % S3: 2 Hz / 4° 正弦连续跟踪
    r3 = sim_discrete_plant(p, vNom, m, 'sine_2hz', struct());
    metrics = [metrics; score_run(r3, p, "Sine_2Hz_4deg", name)];

    % S4: 45° 大阶跃力矩饱和 + 0.04 N*m 输出侧库仑摩擦
    r4 = sim_discrete_plant(p, vNom, m, 'large_step_fric', struct('coulombLoad', p.coulombLoadNm));
    metrics = [metrics; score_run(r4, p, "Step45_Sat_Friction", name)];

    % S5: 14-bit 编码器量化 + 0.5 LSB 高斯测量噪声（20 固定种子统计）
    duList = zeros(20, 1);
    osList = zeros(20, 1);
    for seed = 1:20
        r5 = sim_discrete_plant(p, vNom, m, 'nominal_step', ...
            struct('quantBits', 14, 'noiseStd', p.encoderNoiseLsb * q14, 'seed', seed));
        duList(seed) = sqrt(mean(diff(r5.cmd(1401:end)).^2)) * 1000.0;
        e5 = r5.q - r5.ref;
        osList(seed) = rad2deg(max(0, max(e5(101:800))));
    end
    r5s = sim_discrete_plant(p, vNom, m, 'nominal_step', ...
        struct('quantBits', 14, 'noiseStd', p.encoderNoiseLsb * q14, 'seed', 42));
    row5 = score_run(r5s, p, "Quant14_Noise_20seed", name);
    row5.HoldDeltaU_mNm = mean(duList);
    row5.Overshoot_deg = mean(osList);
    metrics = [metrics; row5];

    if m == 2 || m == 4
        goldenScenarios.(char(name)) = r1;
    end
end
disp(metrics);
writetable(metrics, fullfile(outDir, 'ablation_metrics.csv'));

% 核验原 S2 基线核心数字未漂移
rowDual = metrics(metrics.Scenario == "Nominal_8deg_Load" & metrics.Controller == "DUAL_PD", :);
rowAd   = metrics(metrics.Scenario == "Nominal_8deg_Load" & metrics.Controller == "DUAL_AD", :);
rowObs  = metrics(metrics.Scenario == "Nominal_8deg_Load" & metrics.Controller == "DUAL_OBS_AD_DOB", :);
assert(abs(rowDual.Overshoot_deg - 4.42) < 0.05, '原 DUAL_PD 基线超调偏离。');
assert(abs(rowAd.Overshoot_deg - 0.27) < 0.05, '原 DUAL_AD 基线超调偏离。');
assert(rowObs.Overshoot_deg < 0.50 && abs(rowObs.LoadedError_deg) < 0.05, '升级版稳态抗扰或超调不达标。');

% --- 3. 49 点二维失配网格 (Jl x Ks) ---
jlScales = linspace(0.5, 2.5, 7);
ksScales = linspace(0.6, 1.4, 7);
gridTable = table();
for mIdx = [3, 4, 5] % DUAL_AD, DUAL_NOTCH, DUAL_OBS_AD_DOB
    m = modeIds(mIdx);
    name = modeNames(mIdx);
    stableCount = 0;
    for i = 1:numel(jlScales)
        for j = 1:numel(ksScales)
            vg = flex_joint_variables(p, struct('loadInertia', jlScales(i)*p.loadInertia, ...
                                                'stiffness', ksScales(j)*p.stiffness));
            [rhoG, ~, ~, ~] = compute_loop_margins(p, vg, m);
            rg = sim_discrete_plant(p, vg, m, 'nominal_step', ...
                struct('quantBits', 14, 'noiseStd', 0.25 * q14, 'seed', 7));
            eg = rg.q - rg.ref;
            osg = rad2deg(max(0, max(eg(101:800))));
            ssg = rad2deg(abs(mean(eg(1801:end))));
            tailPP = rad2deg(max(eg(1801:end)) - min(eg(1801:end)));
            isStable = (rhoG < 1.0) && (osg < 6.0) && (tailPP < 0.8);
            stableCount = stableCount + double(isStable);
            gridTable = [gridTable; table(name, jlScales(i), ksScales(j), rhoG, osg, ssg, tailPP, isStable, ...
                'VariableNames', {'Controller','Jl_scale','Ks_scale','MaxPoleRadius','Overshoot_deg','LoadedErr_deg','TailPP_deg','Stable'})];
        end
    end
    fprintf('Grid49 %-16s: %d / 49 strictly stable\n', name, stableCount);
end
writetable(gridTable, fullfile(outDir, 'mismatch_grid_49.csv'));
obsGridStable = sum(gridTable.Stable(gridTable.Controller == "DUAL_OBS_AD_DOB"));
assert(obsGridStable == 49, '升级版控制器在 49 点失配网格未达到 49/49 稳定。');

% --- 4. Simulink 逐拍高保真验证（若当前 MATLAB 安装了 Simulink 则自动执行） ---
simulinkMaxErrAd = NaN;
simulinkMaxErrObs = NaN;
hasSimulink = ~isempty(ver('simulink')) && license('test', 'Simulink');
if hasSimulink
    origFileGen = Simulink.fileGenControl('getConfig');
    Simulink.fileGenControl('set', 'CacheFolder', outDir, 'CodeGenFolder', outDir, 'createDir', true);
    cleanupFileGen = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', origFileGen));

    modelFile = build_flex_joint_model(outDir);
    [~, modelName] = fileparts(modelFile);
    load_system(modelFile);
    cleanupSlx = onCleanup(@() close_system(modelName, 0));

    simulinkMaxErrAd  = verify_simulink_mode(modelName, p, vNom, 2, goldenScenarios.DUAL_AD);
    simulinkMaxErrObs = verify_simulink_mode(modelName, p, vNom, 4, goldenScenarios.DUAL_OBS_AD_DOB);
    fprintf('Simulink vs Exact ZOH max |q_err|: DUAL_AD=%.3e rad, DUAL_OBS_AD_DOB=%.3e rad\n', ...
        simulinkMaxErrAd, simulinkMaxErrObs);
    assert(simulinkMaxErrAd < 1e-6, 'DUAL_AD Simulink 与离散模型偏差超过 1e-6 rad。');
    assert(simulinkMaxErrObs < 1e-6, 'DUAL_OBS_AD_DOB Simulink 与离散模型偏差超过 1e-6 rad。');
else
    fprintf('INFO: Simulink not available in this MATLAB environment; Simulink parity marked NOT RUN.\n');
end

% --- 5. 导出黄金轨迹 CSV 供 C99 SIL / STM32 PIL 验证 ---
rGold = goldenScenarios.DUAL_OBS_AD_DOB;
goldTable = table((0:numel(rGold.t)-1).', rGold.t, rGold.ref, rGold.refVel, ...
    rGold.thetaM, rGold.q, rGold.cmd, rGold.dobEst, ...
    'VariableNames', {'tick','time_s','ref_rad','ref_vel_rad_s','theta_m_rad','q_rad','cmd_Nm','dob_est_Nm'});
writetable(goldTable, fullfile(outDir, 'golden_obs_ad_dob.csv'));

report = struct('metrics', metrics, 'freqRows', freqRows, 'obsGridStable', obsGridStable, ...
    'simulinkRan', hasSimulink, 'simulinkMaxErrAd', simulinkMaxErrAd, ...
    'simulinkMaxErrObs', simulinkMaxErrObs);
fprintf('PASS: run_flex_joint_upgrade completed. Outputs in %s\n', outDir);
end

function maxErr = verify_simulink_mode(modelName, p, v, modeId, refRun)
in = Simulink.SimulationInput(modelName);
t = refRun.t;
cfg = struct('mode', modeId, 'sampleTime', p.sampleTime, 'ratio', p.ratio, ...
    'motorInertia', p.motorInertia, 'motorFriction', p.motorFriction, ...
    'loadFriction', p.loadFriction, 'motorTorqueLimit', p.motorTorqueLimit, ...
    'kp', p.kp, 'kd', p.kd, 'activeDampingBaseline', p.activeDampingBaseline, ...
    'activeDampingObs', p.activeDampingObs, 'notchB', v.notchB, 'notchA', v.notchA, ...
    'kmPos', v.kmPos, 'kmVel', v.kmVel, 'kqPos', v.kqPos, 'kqVel', v.kqVel, ...
    'aTau', v.aTau, 'aDob', v.aDob, 'jlDob', v.jlDob, 'dobLimitNm', p.dobLimitNm, ...
    'encQuantumMotor', 0.0, 'encQuantumLoad', 0.0, ...
    'usePositionDiffForMotorSpeed', false);
in = in.setVariable('plantA', v.plantA, 'Workspace', modelName);
in = in.setVariable('plantB', v.plantB, 'Workspace', modelName);
in = in.setVariable('initialState', zeros(5,1), 'Workspace', modelName);
in = in.setVariable('ctrlCfg', cfg, 'Workspace', modelName);
in = in.setVariable('refPosTs', timeseries(refRun.ref, t), 'Workspace', modelName);
in = in.setVariable('refVelTs', timeseries(refRun.refVel, t), 'Workspace', modelName);
in = in.setVariable('loadDistTs', timeseries(refRun.loadDist, t), 'Workspace', modelName);
out = sim(in);
qSlx = interp1(out.plantTrace.Time, out.plantTrace.Data(:,3), t);
maxErr = max(abs(qSlx - refRun.q));
end

function res = sim_discrete_plant(p, v, modeId, scenario, opts)
Ts = p.sampleTime;
N = p.ratio;
Tlim = p.motorTorqueLimit;
nTicks = round(p.stopTime / Ts) + 1;
t = (0:nTicks-1).' * Ts;

ref = zeros(nTicks, 1);
refVel = zeros(nTicks, 1);
loadDist = zeros(nTicks, 1);
if strcmp(scenario, 'nominal_step')
    ref = p.stepRad * double(t >= p.stepTime - 1e-9);
    loadDist = p.loadTorque * double(t >= p.loadTime - 1e-9);
elseif strcmp(scenario, 'sine_2hz')
    amp = deg2rad(4.0);
    w = 2 * pi * 2.0;
    ref = amp * sin(w * t);
    refVel = amp * w * cos(w * t);
elseif strcmp(scenario, 'large_step_fric')
    ref = p.largeStepRad * double(t >= p.stepTime - 1e-9);
    loadDist = p.loadTorque * double(t >= 1.0 - 1e-9);
else
    error('Unknown scenario: %s', scenario);
end

quantBits = 0; if isfield(opts, 'quantBits'), quantBits = opts.quantBits; end
noiseStd = 0;  if isfield(opts, 'noiseStd'), noiseStd = opts.noiseStd; end
coulombLoad = 0; if isfield(opts, 'coulombLoad'), coulombLoad = opts.coulombLoad; end
seed = 0; if isfield(opts, 'seed'), seed = opts.seed; end
rng(seed, 'twister');
qStep = 0;
if quantBits > 0, qStep = 2 * pi / (2^quantBits); end
useDiffMotor = (quantBits > 0) || (noiseStd > 0);

x = zeros(5, 1);
uActing = 0.0; % 刚结束拍 [k-1, k) 实际驱动对象的力矩
uHeld = 0.0;   % 当前拍 [k, k+1) 驱动对象的力矩 (Unit Delay 输出)
thmH = 0; ommH = 0; qH = 0; qdH = 0; taumH = 0; rDob = 0;
qPrev = 0; tmPrev = 0; nz1 = 0; nz2 = 0;

thetaM = zeros(nTicks, 1);
qOut = zeros(nTicks, 1);
cmdOut = zeros(nTicks, 1);
dobOut = zeros(nTicks, 1);
dtRk4 = p.solverStep;

for k = 1:nTicks
    ym = x(1); yq = x(3);
    if noiseStd > 0
        ym = ym + noiseStd * randn();
        yq = yq + noiseStd * randn();
    end
    if qStep > 0
        ym = round(ym / qStep) * qStep;
        yq = round(yq / qStep) * qStep;
    end

    if k == 1
        thmH = ym; ommH = 0; qH = yq; qdH = 0; taumH = 0; rDob = 0;
        omMeas = x(2) / N; if useDiffMotor, omMeas = 0; end
        qdDiff = 0;
    else
        pPrev = N * p.motorInertia * ommH + v.jlDob * qdH;
        taumPrev = taumH;
        taumH = v.aTau * taumH + (1.0 - v.aTau) * uActing;
        thmP = thmH + Ts * ommH; im = ym - thmP;
        thmH = thmP + v.kmPos * im; ommH = ommH + v.kmVel * im;
        qP = qH + Ts * qdH; iq = yq - qP;
        qH = qP + v.kqPos * iq; qdH = qdH + v.kqVel * iq;
        pCurr = N * p.motorInertia * ommH + v.jlDob * qdH;
        dRaw = N * 0.5 * (taumPrev + taumH) - N * p.motorFriction * ommH ...
               - p.loadFriction * qdH - (pCurr - pPrev) / Ts;
        rDob = v.aDob * rDob + (1.0 - v.aDob) * dRaw;

        if useDiffMotor
            omMeas = (ym - tmPrev) / (N * Ts);
        else
            omMeas = x(2) / N;
        end
        qdDiff = (yq - qPrev) / Ts;
    end
    qPrev = yq; tmPrev = ym;

    if modeId == 0
        uReq = (p.kp * (ref(k) - ym / N) - p.kd * omMeas) / N;
    elseif modeId == 1
        uReq = (p.kp * (ref(k) - yq) - p.kd * omMeas) / N;
    elseif modeId == 2
        uReq = (p.kp * (ref(k) - yq) - p.kd * omMeas - p.activeDampingBaseline * qdDiff) / N;
    elseif modeId == 3
        ep = ref(k) - yq;
        epF = v.notchB(1) * ep + nz1;
        nz1 = v.notchB(2) * ep - v.notchA(2) * epF + nz2;
        nz2 = v.notchB(3) * ep - v.notchA(3) * epF;
        uReq = (p.kp * epF - p.kd * omMeas) / N;
    else
        dComp = min(max(rDob, -p.dobLimitNm), p.dobLimitNm);
        uReq = (p.kp * (ref(k) - qH) - p.kd * (ommH / N - refVel(k)) ...
                - p.activeDampingObs * (qdH - refVel(k)) + dComp) / N;
    end

    uSat = min(max(uReq, -Tlim), Tlim);
    thetaM(k) = x(1); qOut(k) = x(3); cmdOut(k) = uHeld; dobOut(k) = rDob;

    if k < nTicks
        if coulombLoad == 0
            x = v.Phi * x + v.Gu * uHeld + v.Gd * loadDist(k);
        else
            for s = 1:4
                k1 = rhs_coulomb(x, uHeld, loadDist(k), v, coulombLoad, p.coulombVelScale);
                k2 = rhs_coulomb(x + 0.5*dtRk4*k1, uHeld, loadDist(k), v, coulombLoad, p.coulombVelScale);
                k3 = rhs_coulomb(x + 0.5*dtRk4*k2, uHeld, loadDist(k), v, coulombLoad, p.coulombVelScale);
                k4 = rhs_coulomb(x + dtRk4*k3, uHeld, loadDist(k), v, coulombLoad, p.coulombVelScale);
                x = x + (dtRk4 / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
            end
        end
    end
    uActing = uHeld;
    uHeld = uSat;
end

res = struct('t', t, 'ref', ref, 'refVel', refVel, 'loadDist', loadDist, ...
    'thetaM', thetaM, 'q', qOut, 'cmd', cmdOut, 'dobEst', dobOut);
end

function dx = rhs_coulomb(x, u, ld, v, cLoad, vScale)
fLoad = cLoad * tanh(x(4) / vScale);
dx = v.plantA * x + v.plantB * [u; ld + fLoad];
end

function row = score_run(r, p, scenarioName, ctrlName)
e = r.q - r.ref;
isStep = max(abs(r.refVel)) < 1e-9;
if isStep
    win = (r.t >= p.stepTime) & (r.t < p.loadTime);
    osDeg = rad2deg(max(0, max(e(win))));
    ldPeakDeg = rad2deg(max(abs(e(r.t >= p.loadTime & r.t < 1.4))));
    ldErrDeg = rad2deg(-mean(e(r.t >= p.stopTime - 0.2)));
    rmsDeg = rad2deg(sqrt(mean(e(win).^2)));
else
    win = (r.t >= 0.5);
    osDeg = NaN; ldPeakDeg = NaN; ldErrDeg = NaN;
    rmsDeg = rad2deg(sqrt(mean(e(win).^2)));
end
holdDeltaU = sqrt(mean(diff(r.cmd(1401:end)).^2)) * 1000.0;
satPct = 100.0 * mean(abs(r.cmd) >= p.motorTorqueLimit - 1e-12);
row = table(string(scenarioName), string(ctrlName), rmsDeg, osDeg, ldPeakDeg, ldErrDeg, ...
    holdDeltaU, satPct, 'VariableNames', {'Scenario','Controller','TrackingRms_deg', ...
    'Overshoot_deg','LoadPeak_deg','LoadedError_deg','HoldDeltaU_mNm','Saturated_pct'});
end

function [rho, Ms, pm, gm] = compute_loop_margins(p, v, modeId)
Ts = p.sampleTime;
N = p.ratio;
if modeId <= 2
    % 7 states: xp(5), uh(1), q_prev(1)
    nS = 7;
    stepFn = @(s, uExt) step_simple(s, uExt, p, v, modeId);
elseif modeId == 3
    % 8 states: xp(5), uh(1), nz1(1), nz2(1)
    nS = 8;
    stepFn = @(s, uExt) step_notch(s, uExt, p, v);
else
    % 12 states: xp(5), uh(1), thmH, ommH, qH, qdH, taumH, rDob
    nS = 12;
    stepFn = @(s, uExt) step_obs(s, uExt, p, v);
end

Acl = zeros(nS, nS); Aol = zeros(nS, nS); Col = zeros(1, nS);
for i = 1:nS
    e = zeros(nS, 1); e(i) = 1.0;
    [Acl(:, i), ~] = stepFn(e, NaN);
    [Aol(:, i), Col(1, i)] = stepFn(e, 0.0);
end
Bol = zeros(nS, 1); Bol(6, 1) = 1.0;
rho = max(abs(eig(Acl)));

freqs = logspace(log10(0.05), log10(250.0), 800);
In = eye(nS);
Lz = zeros(numel(freqs), 1);
for k = 1:numel(freqs)
    z = exp(2i * pi * freqs(k) * Ts);
    Lz(k) = Col * ((z * In - Aol) \ Bol);
end
Ms = max(abs(1 ./ (1 + Lz)));
mag = abs(Lz);
gc = find(diff(sign(mag - 1.0)) ~= 0);
if isempty(gc)
    pm = NaN;
else
    pms = zeros(size(gc));
    for i = 1:numel(gc)
        ang = rad2deg(angle(Lz(gc(i))));
        d = mod(ang + 180.0, 360.0);
        if d > 180.0, d = 360.0 - d; end
        pms(i) = d;
    end
    pm = min(pms);
end
pc = find(diff(sign(imag(Lz))) ~= 0);
gms = [];
for i = 1:numel(pc)
    if real(Lz(pc(i))) < 0
        gms(end+1) = -20 * log10(abs(real(Lz(pc(i))))); %#ok<AGROW>
    end
end
if isempty(gms), gm = Inf; else, gm = min(gms); end
end

function [sn, yol] = step_simple(s, uExt, p, v, modeId)
N = p.ratio; Ts = p.sampleTime;
xp = s(1:5); uh = s(6); qPrev = s(7);
xpN = v.Phi * xp + v.Gu * uh;
if modeId == 0
    uReq = (-p.kp * (xpN(1) / N) - p.kd * (xpN(2) / N)) / N;
elseif modeId == 1
    uReq = (-p.kp * xpN(3) - p.kd * (xpN(2) / N)) / N;
else
    uReq = (-p.kp * xpN(3) - p.kd * (xpN(2) / N) - p.activeDampingBaseline * (xpN(3) - qPrev) / Ts) / N;
end
if isnan(uExt), uhN = uReq; else, uhN = uExt; end
sn = [xpN; uhN; xpN(3)];
yol = -uReq;
end

function [sn, yol] = step_notch(s, uExt, p, v)
N = p.ratio;
xp = s(1:5); uh = s(6); nz1 = s(7); nz2 = s(8);
xpN = v.Phi * xp + v.Gu * uh;
ep = -xpN(3);
epF = v.notchB(1) * ep + nz1;
nz1N = v.notchB(2) * ep - v.notchA(2) * epF + nz2;
nz2N = v.notchB(3) * ep - v.notchA(3) * epF;
uReq = (p.kp * epF - p.kd * (xpN(2) / N)) / N;
if isnan(uExt), uhN = uReq; else, uhN = uExt; end
sn = [xpN; uhN; nz1N; nz2N];
yol = -uReq;
end

function [sn, yol] = step_obs(s, uExt, p, v)
N = p.ratio; Ts = p.sampleTime;
xp = s(1:5); uh = s(6);
thmH = s(7); ommH = s(8); qH = s(9); qdH = s(10); taumH = s(11); rDob = s(12);
xpN = v.Phi * xp + v.Gu * uh;
taumN = v.aTau * taumH + (1.0 - v.aTau) * uh;
thmP = thmH + Ts * ommH; im = xpN(1) - thmP;
thmN = thmP + v.kmPos * im; ommN = ommH + v.kmVel * im;
qP = qH + Ts * qdH; iq = xpN(3) - qP;
qN = qP + v.kqPos * iq; qdN = qdH + v.kqVel * iq;
pPrev = N * p.motorInertia * ommH + v.jlDob * qdH;
pCurr = N * p.motorInertia * ommN + v.jlDob * qdN;
dRaw = N * 0.5 * (taumH + taumN) - N * p.motorFriction * ommN ...
       - p.loadFriction * qdN - (pCurr - pPrev) / Ts;
rN = v.aDob * rDob + (1.0 - v.aDob) * dRaw;
uReq = (-p.kp * qN - p.kd * (ommN / N) - p.activeDampingObs * qdN + rN) / N;
if isnan(uExt), uhN = uReq; else, uhN = uExt; end
sn = [xpN; uhN; thmN; ommN; qN; qdN; taumN; rN];
yol = -uReq;
end
