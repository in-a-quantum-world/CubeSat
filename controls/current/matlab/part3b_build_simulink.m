%% Part 3b: build svarog_1axis.slx by script and run it
%  Same model as svarog_simulate.m without the sensor noise:
%    controller   tau_cmd = Kp*(theta - b) + Kd*theta_dot + Kw*w_wheel,   b_dot = -kb*w_wheel
%    motor        current command limited to I_max, voltage limited to V_bus and held for one
%                 control period, i = (V - Kt*w_wheel)/R, tau = Kt*i
%    cube         I*theta_ddot = MgL*sin(theta) - tau
%    wheel        I_w*w_dot = tau
clear; clc; close all
P = svarog_params();
v = struct('I_cube', P.I, 'I_w', P.I_w, 'MgL', P.MgL, 'Kt', P.Kt, 'R_m', P.R, 'V_bus', P.V_bus, 'I_max', P.I_max, ...
           'Kp', P.Kp, 'Kd', P.Kd, 'Kw', P.Kw, 'kb', P.kb, 'theta0', deg2rad(1), ...
           'Ts', 1/P.f_ctrl, 'lag', P.delay/P.f_ctrl);
f = fieldnames(v);
for k = 1:numel(f), assignin('base', f{k}, v.(f{k})); end

sys = 'svarog_1axis';
if bdIsLoaded(sys), close_system(sys, 0); end
if isfile([sys '.slx']), delete([sys '.slx']); end
new_system(sys); open_system(sys);
set_param(sys, 'StopTime', '3', 'Solver', 'ode45', 'MaxStep', '0.001');

add = @(lib, name, col, row, varargin) add_block(lib, [sys '/' name], ...
    'Position', [60+140*col, 60+90*row, 120+140*col, 100+90*row], varargin{:});
bGain = 'simulink/Math Operations/Gain';        bSum = 'simulink/Math Operations/Sum';
bSat  = 'simulink/Discontinuities/Saturation';  bInt = 'simulink/Continuous/Integrator';
bLag  = 'simulink/Continuous/Transport Delay';  bLog = 'simulink/Sinks/To Workspace';

% controller
add(bLag,  'lag_th',    0, 0, 'DelayTime', 'lag', 'InitialOutput', 'theta0');
add(bSum,  'err',       1, 0, 'Inputs', '+-');
add(bGain, 'Kp',        2, 0, 'Gain', 'Kp');
add(bLag,  'lag_om',    0, 1, 'DelayTime', 'lag');
add(bGain, 'Kd',        2, 1, 'Gain', 'Kd');
add(bGain, 'Kw',        2, 2, 'Gain', 'Kw');
add(bSum,  'tau_cmd',   3, 0, 'Inputs', '+++');
add(bGain, 'to_amps',   4, 0, 'Gain', '1/Kt');
add(bSat,  'i_cmd',     5, 0, 'UpperLimit', 'I_max', 'LowerLimit', '-I_max');
add(bGain, 'times_R',   6, 0, 'Gain', 'R_m');
add(bGain, 'back_emf',  6, 2, 'Gain', 'Kt');
add(bSum,  'V_cmd',     7, 0, 'Inputs', '++');
add(bSat,  'V_limit',   8, 0, 'UpperLimit', 'V_bus', 'LowerLimit', '-V_bus');
add('simulink/Discrete/Zero-Order Hold', 'hold', 9, 0, 'SampleTime', 'Ts');
% motor
add(bSum,  'V_minus_emf', 1, 3, 'Inputs', '+-');
add(bGain, 'over_R',    2, 3, 'Gain', '1/R_m');
add(bSat,  'i_limit',   3, 3, 'UpperLimit', 'I_max', 'LowerLimit', '-I_max');
add(bGain, 'torque',    4, 3, 'Gain', 'Kt');
add(bLog,  'log_tau',   5, 3, 'VariableName', 'tau_log', 'SaveFormat', 'Array');
% cube
add(bSum,  'body',      1, 4, 'Inputs', '+-');
add(bGain, 'over_I',    2, 4, 'Gain', '1/I_cube');
add(bInt,  'int_om',    3, 4);
add(bInt,  'int_th',    4, 4, 'InitialCondition', 'theta0');
add(bGain, 'to_deg',    5, 4, 'Gain', '180/pi');
add(bLog,  'log_th',    6, 4, 'VariableName', 'theta_log', 'SaveFormat', 'Array');
add(bGain, 'gravity',   2, 5, 'Gain', 'MgL');
add('simulink/Math Operations/Trigonometric Function', 'sin', 3, 5, 'Operator', 'sin');
% wheel
add(bGain, 'over_Iw',   1, 6, 'Gain', '1/I_w');
add(bInt,  'int_ww',    2, 6);
add(bGain, 'to_rpm',    3, 6, 'Gain', '60/(2*pi)');
add(bLog,  'log_rpm',   4, 6, 'VariableName', 'rpm_log', 'SaveFormat', 'Array');
% balance-point loop
add(bGain, 'minus_kb',  1, 7, 'Gain', '-kb');
add(bInt,  'int_bal',   2, 7);
add(bGain, 'bal_deg',   3, 7, 'Gain', '180/pi');
add(bLog,  'log_bal',   4, 7, 'VariableName', 'bal_log', 'SaveFormat', 'Array');

L = @(a, b) add_line(sys, a, b, 'autorouting', 'on');
L('int_th/1', 'lag_th/1');    L('lag_th/1', 'err/1');       L('int_bal/1', 'err/2');
L('err/1', 'Kp/1');           L('Kp/1', 'tau_cmd/1');
L('int_om/1', 'lag_om/1');    L('lag_om/1', 'Kd/1');        L('Kd/1', 'tau_cmd/2');
L('int_ww/1', 'Kw/1');        L('Kw/1', 'tau_cmd/3');
L('tau_cmd/1', 'to_amps/1');  L('to_amps/1', 'i_cmd/1');    L('i_cmd/1', 'times_R/1');
L('times_R/1', 'V_cmd/1');    L('int_ww/1', 'back_emf/1');  L('back_emf/1', 'V_cmd/2');
L('V_cmd/1', 'V_limit/1');    L('V_limit/1', 'hold/1');
L('hold/1', 'V_minus_emf/1'); L('back_emf/1', 'V_minus_emf/2');
L('V_minus_emf/1', 'over_R/1'); L('over_R/1', 'i_limit/1'); L('i_limit/1', 'torque/1');
L('torque/1', 'log_tau/1');   L('torque/1', 'body/2');      L('torque/1', 'over_Iw/1');
L('int_th/1', 'sin/1');       L('sin/1', 'gravity/1');      L('gravity/1', 'body/1');
L('body/1', 'over_I/1');      L('over_I/1', 'int_om/1');    L('int_om/1', 'int_th/1');
L('int_th/1', 'to_deg/1');    L('to_deg/1', 'log_th/1');
L('over_Iw/1', 'int_ww/1');   L('int_ww/1', 'to_rpm/1');    L('to_rpm/1', 'log_rpm/1');
L('int_ww/1', 'minus_kb/1');  L('minus_kb/1', 'int_bal/1');
L('int_bal/1', 'bal_deg/1');  L('bal_deg/1', 'log_bal/1');
save_system(sys);

out = sim(sys);
t = out.tout;  th = out.theta_log;  rpm = out.rpm_log;  tau = out.tau_log;  bal = out.bal_log;
Rm = svarog_simulate(P, 'noise', false, 'T', 3);
fprintf('Simulink:        rms tilt %.3f deg, peak %.3f N m, %.0f rpm\n', sqrt(mean(th.^2)), max(abs(tau)), max(abs(rpm)));
fprintf('svarog_simulate: rms tilt %.3f deg, peak %.3f N m, %.0f rpm\n', sqrt(mean(Rm.theta.^2)), max(abs(Rm.tau)), max(abs(Rm.rpm)));
figure
subplot(3,1,1); plot(t, th, Rm.t, Rm.theta, '--', t, bal, ':'); grid on; ylabel('tilt (deg)')
legend('Simulink', 'svarog\_simulate', 'balance point'); title('recover from 1 deg, tuned gains, no sensor noise')
subplot(3,1,2); plot(t, rpm, Rm.t, Rm.rpm, '--'); grid on; ylabel('wheel (rpm)')
subplot(3,1,3); plot(t, tau, Rm.t, Rm.tau, '--'); grid on; ylabel('\tau (N m)'); xlabel('t (s)')
