function R = svarog_simulate(P, varargin)
% Nonlinear one-axis simulation of the cube on the stand with the 200 Hz controller.
% Follows sim() in tuning/svarog_tune3.py: voltage-limited motor with back-EMF,
% current limit, measurement lag and sensor noise.
%
%   R = svarog_simulate(P, 'name', value, ...)
%     theta0   initial tilt, rad                      (default 1 deg)
%     omega0   initial tilt rate, rad/s               (default 0)
%     T        duration, s                            (default 3)
%     e_off    sideways centre-of-mass offset, m      (default 0)
%     inj      torque added to the motor command, N m, one value per control step
%     gains    struct with Kp, Kd, Kw, kb             (default: the tuned gains in P)
%     noise    true or false                          (default true)
%     seed     random seed for the sensor noise       (default 0)
%
%   R.t (s), R.theta (deg), R.bal (deg), R.rpm, R.tau (N m), R.current (A),
%   R.power (W), R.sat (voltage or current limit reached), R.fell, R.t_fall (s)

o = struct('theta0', deg2rad(1), 'omega0', 0, 'T', 3, 'e_off', 0, 'inj', [], ...
           'gains', [], 'noise', true, 'seed', 0);
for k = 1:2:numel(varargin)
    if ~isfield(o, varargin{k}), error('svarog_simulate: unknown option %s', varargin{k}); end
    o.(varargin{k}) = varargin{k+1};
end
g = o.gains;  if isempty(g), g = P; end

dt = 1/P.f_ctrl;  n = round(o.T/dt);  sub = 2;  h = dt/sub;
inj = zeros(n, 1);  m = min(n, numel(o.inj));  inj(1:m) = o.inj(1:m);
rng(o.seed);
na = o.noise*P.angle_noise*randn(n, 1);
ng = o.noise*P.gyro_noise*randn(n, 1);
Mge = P.M*P.g*o.e_off;
clip = @(x, lim) max(min(x, lim), -lim);

th = o.theta0;  om = o.omega0;  ww = 0;  bal = 0;
pipe = repmat([th; om], 1, P.delay + 1);          % column 1 is P.delay samples old
R.t = (0:n-1)'*dt;
R.theta = zeros(n, 1);  R.bal = zeros(n, 1);  R.rpm = zeros(n, 1);  R.tau = zeros(n, 1);
R.current = zeros(n, 1);  R.power = zeros(n, 1);  R.sat = false(n, 1);
R.fell = false;  R.t_fall = NaN;

for k = 1:n
    % controller, once per control period
    pipe = [pipe(:, 2:end) [th; om]];
    th_m = pipe(1, 1) + na(k);
    om_m = pipe(2, 1) + ng(k);
    bal  = bal - g.kb*ww*dt;                       % balance-point loop
    tau_cmd = g.Kp*(th_m - bal) + g.Kd*om_m + g.Kw*ww + inj(k);
    i_cmd = clip(tau_cmd/P.Kt, P.I_max);
    V_cmd = i_cmd*P.R + P.Kt*ww;                   % voltage that gives i_cmd at this wheel speed
    V     = clip(V_cmd, P.V_bus);

    % plant over one control period, RK4 in two half steps, V held constant
    i_sum = 0;
    for j = 1:sub
        x = [th; om; ww];
        [k1, i1] = deriv(x,          V, P, Mge, clip);
        k2       = deriv(x + h/2*k1, V, P, Mge, clip);
        k3       = deriv(x + h/2*k2, V, P, Mge, clip);
        k4       = deriv(x + h*k3,   V, P, Mge, clip);
        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        th = x(1);  om = x(2);  ww = x(3);
        i_sum = i_sum + i1/sub;
    end

    R.theta(k) = rad2deg(th);  R.bal(k) = rad2deg(bal);  R.rpm(k) = ww*60/(2*pi);
    R.current(k) = i_sum;  R.tau(k) = P.Kt*i_sum;  R.power(k) = abs(V*i_sum);
    R.sat(k) = abs(V_cmd) > P.V_bus || abs(tau_cmd/P.Kt) > P.I_max;

    if abs(th) > P.theta_fall
        R.fell = true;  R.t_fall = R.t(k);
        R.theta(k+1:end) = R.theta(k);  R.bal(k+1:end) = R.bal(k);  R.rpm(k+1:end) = R.rpm(k);
        break
    end
end
end

function [dx, i] = deriv(x, V, P, Mge, clip)
% x = [theta; theta_dot; w_wheel]
i   = clip((V - P.Kt*x(3))/P.R, P.I_max);
tau = P.Kt*i;
dx  = [x(2); (P.MgL*sin(x(1)) + Mge*cos(x(1)) - tau)/P.I; tau/P.I_w];
end
