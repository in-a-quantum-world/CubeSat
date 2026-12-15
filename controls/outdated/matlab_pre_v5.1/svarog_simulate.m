function R = svarog_simulate(P, opts)
% Nonlinear one-axis simulation with a discrete PID loop.
% R has fields t, theta (deg), rpm, tau, sat (logical).
arguments
    P
    opts.theta0   = P.theta_rec     % rad
    opts.theta_ref = 0              % rad
    opts.T        = 3               % s
    opts.tau_dist = 0               % N m, applied for t in dist_t
    opts.dist_t   = [0 inf]
    opts.noise    = true
    opts.seed     = 0
    opts.Kp = P.Kp
    opts.Kd = P.Kd
    opts.Ki = P.Ki
end
rng(opts.seed);
dt = 1/P.f_ctrl;  n = floor(opts.T/dt);
x = [opts.theta0; 0; 0];                       % theta, theta_dot, w_wheel
pipe = repmat(x(1:2), 1, P.delay+1);
integ = 0;
R.t = (0:n-1)'*dt;  R.theta = zeros(n,1);  R.rpm = zeros(n,1);  R.tau = zeros(n,1);  R.sat = false(n,1);

for k = 1:n
    pipe = [pipe(:,2:end) x(1:2)];
    th_m = pipe(1,1) + opts.noise*P.angle_noise*randn;
    om_m = pipe(2,1) + opts.noise*P.gyro_noise*randn;

    e = th_m - opts.theta_ref;
    tau_cmd = opts.Kp*e + opts.Kd*om_m + opts.Ki*integ;
    i_cmd = max(min(tau_cmd/P.Kt, P.I_max), -P.I_max);
    tau   = max(min(i_cmd*P.Kt, P.tau_max), -P.tau_max);
    sat   = abs(tau) < abs(tau_cmd) - 1e-9;
    if abs(x(3)) >= P.w_max && sign(tau) == sign(x(3)), tau = 0; sat = true; end
    if ~sat, integ = integ + e*dt; end

    t = R.t(k);
    td = opts.tau_dist*(t >= opts.dist_t(1) && t < opts.dist_t(2));
    f = @(~,y) [y(2); (P.mgd*sin(y(1)) - tau + td)/P.I; tau/P.I_w];
    [~, Y] = ode45(f, [0 dt/2 dt], x);
    x = Y(end,:)';
    if abs(x(1)) > pi/2, x(1) = sign(x(1))*pi/2; x(2) = 0; end

    R.theta(k) = rad2deg(x(1));  R.rpm(k) = x(3)*60/(2*pi);  R.tau(k) = tau;  R.sat(k) = sat;
end
end
