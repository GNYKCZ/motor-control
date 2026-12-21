function modelFile = build_flex_joint_model()
% BUILD_FLEX_JOINT_MODEL 从脚本生成可审查的 Simulink 闭环模型 flex_joint_upgraded.slx。
% 结构：离散参考/扰动 → Level-2 控制器 S-Function (1 ms) → Unit Delay (一拍延迟)
%       → 连续 5 状态双惯量对象 (ode4, 250 us) → 编码器零阶保持/量化 → 反馈闭环。

root = fileparts(mfilename('fullpath'));
model = 'flex_joint_upgraded';
modelFile = fullfile(root, [model '.slx']);
if bdIsLoaded(model)
    close_system(model, 0);
end
if isfile(modelFile)
    delete(modelFile);
end
new_system(model);
cleanup = onCleanup(@() close_system(model, 0));

p = flex_joint_parameters();
v = flex_joint_variables(p);

set_param(model, 'Solver', 'ode4', 'FixedStep', num2str(p.solverStep, 16), ...
    'StopTime', num2str(p.stopTime, 16), 'ReturnWorkspaceOutputs', 'on');
set_param(model, 'InitFcn', "addpath(fileparts(get_param(bdroot,'FileName')));");

% 外部时间序列参考与负载（支持阶跃、2 Hz 正弦、7 段 S 曲线及任意扰动）
add_block('simulink/Sources/From Workspace', [model '/Ref_pos'], ...
    'Position', [30 30 110 60], 'VariableName', 'refPosTs', 'Interpolate', 'off');
add_block('simulink/Sources/From Workspace', [model '/Ref_vel'], ...
    'Position', [30 85 110 115], 'VariableName', 'refVelTs', 'Interpolate', 'off');
add_block('simulink/Sources/From Workspace', [model '/Load_dist'], ...
    'Position', [520 185 600 215], 'VariableName', 'loadDistTs', 'Interpolate', 'off');

add_block('simulink/Signal Routing/Mux', [model '/Ctrl_in'], ...
    'Position', [185 35 190 175], 'Inputs', '5');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [model '/Controller'], ...
    'Position', [230 75 375 135], 'FunctionName', 'flex_joint_ctrl_sfun', 'Parameters', 'ctrlCfg');
add_block('simulink/Signal Routing/Demux', [model '/Ctrl_out'], ...
    'Position', [405 75 410 135], 'Outputs', '3');
add_block('simulink/Discrete/Unit Delay', [model '/One_tick_delay'], ...
    'Position', [450 68 505 102], 'SampleTime', 'sampleTime', 'InitialCondition', '0');

add_block('simulink/Signal Routing/Mux', [model '/Plant_in'], ...
    'Position', [640 70 645 140], 'Inputs', '2');
add_block('simulink/Continuous/State-Space', [model '/Flexible_joint'], ...
    'Position', [680 70 790 140], 'A', 'plantA', 'B', 'plantB', 'C', 'eye(5)', ...
    'D', 'zeros(5,2)', 'X0', 'initialState');

% 反馈抽取与 1 ms 零阶保持采样
add_block('simulink/Math Operations/Gain', [model '/Sensor_map'], ...
    'Position', [650 280 760 320], 'Gain', 'sensorMap', 'Multiplication', 'Matrix(K*u)', ...
    'Orientation', 'left');
add_block('simulink/Discrete/Zero-Order Hold', [model '/Encoder_ZOH'], ...
    'Position', [510 280 595 320], 'SampleTime', 'sampleTime', 'Orientation', 'left');
add_block('simulink/Signal Routing/Demux', [model '/Sensor_demux'], ...
    'Position', [440 272 445 328], 'Outputs', '3', 'Orientation', 'left');
add_block('simulink/Discontinuities/Quantizer', [model '/Quant_motor'], ...
    'Position', [320 262 370 288], 'QuantizationInterval', 'encQuantumMotor', 'Orientation', 'left');
add_block('simulink/Discontinuities/Quantizer', [model '/Quant_load'], ...
    'Position', [320 312 370 338], 'QuantizationInterval', 'encQuantumLoad', 'Orientation', 'left');

% 日志输出
add_block('simulink/Sinks/To Workspace', [model '/Plant_trace'], ...
    'Position', [840 90 935 120], 'VariableName', 'plantTrace', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [model '/Cmd_trace'], ...
    'Position', [540 25 635 55], 'VariableName', 'cmdTrace', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [model '/Est_dob_trace'], ...
    'Position', [450 130 545 160], 'VariableName', 'dobTrace', 'SaveFormat', 'Timeseries');

lines = {
    'Ref_pos/1', 'Ctrl_in/1';
    'Ref_vel/1', 'Ctrl_in/2';
    'Quant_motor/1', 'Ctrl_in/3';
    'Sensor_demux/2', 'Ctrl_in/4';
    'Quant_load/1', 'Ctrl_in/5';
    'Ctrl_in/1', 'Controller/1';
    'Controller/1', 'Ctrl_out/1';
    'Ctrl_out/1', 'One_tick_delay/1';
    'Ctrl_out/3', 'Est_dob_trace/1';
    'One_tick_delay/1', 'Plant_in/1';
    'One_tick_delay/1', 'Cmd_trace/1';
    'Load_dist/1', 'Plant_in/2';
    'Plant_in/1', 'Flexible_joint/1';
    'Flexible_joint/1', 'Plant_trace/1';
    'Flexible_joint/1', 'Sensor_map/1';
    'Sensor_map/1', 'Encoder_ZOH/1';
    'Encoder_ZOH/1', 'Sensor_demux/1';
    'Sensor_demux/1', 'Quant_motor/1';
    'Sensor_demux/3', 'Quant_load/1'};
for k = 1:size(lines, 1)
    add_line(model, lines{k, 1}, lines{k, 2}, 'autorouting', 'on');
end

% 写入默认 ModelWorkspace 变量，保证用户直接点击运行按钮即可跑通
mw = get_param(model, 'ModelWorkspace');
t = (0:p.sampleTime:p.stopTime).';
ctrlCfg = make_ctrl_cfg(p, v, 4, false);
assignin(mw, 'plantA', v.plantA);
assignin(mw, 'plantB', v.plantB);
assignin(mw, 'initialState', zeros(5, 1));
assignin(mw, 'sensorMap', [1 0 0 0 0; 0 1 0 0 0; 0 0 1 0 0]);
assignin(mw, 'sampleTime', p.sampleTime);
assignin(mw, 'encQuantumMotor', 0);
assignin(mw, 'encQuantumLoad', 0);
assignin(mw, 'ctrlCfg', ctrlCfg);
assignin(mw, 'refPosTs', timeseries(p.stepRad * double(t >= p.stepTime - 1e-9), t));
assignin(mw, 'refVelTs', timeseries(zeros(size(t)), t));
assignin(mw, 'loadDistTs', timeseries(p.loadTorque * double(t >= p.loadTime - 1e-9), t));

save_system(model, modelFile);
end

function cfg = make_ctrl_cfg(p, v, mode, useDiffMotor)
cfg = struct();
cfg.mode = mode;
cfg.sampleTime = p.sampleTime;
cfg.ratio = p.ratio;
cfg.motorInertia = p.motorInertia;
cfg.motorFriction = p.motorFriction;
cfg.loadFriction = p.loadFriction;
cfg.motorTorqueLimit = p.motorTorqueLimit;
cfg.kp = p.kp;
cfg.kd = p.kd;
cfg.activeDampingBaseline = p.activeDampingBaseline;
cfg.activeDampingObs = p.activeDampingObs;
cfg.notchB = v.notchB;
cfg.notchA = v.notchA;
cfg.kmPos = v.kmPos;
cfg.kmVel = v.kmVel;
cfg.kqPos = v.kqPos;
cfg.kqVel = v.kqVel;
cfg.aTau = v.aTau;
cfg.aDob = v.aDob;
cfg.jlDob = v.jlDob;
cfg.dobLimitNm = p.dobLimitNm;
cfg.usePositionDiffForMotorSpeed = useDiffMotor;
end
