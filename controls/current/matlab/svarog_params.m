function P = svarog_params()
% Plant, motor, loop and controller parameters for the V5.1 design.
% These are the same numbers as tuning/svarog_tune3.py.

% cube on the stand (Structures V5.1)
P.M   = 0.794;                  % kg, cube 0.6689 + stand 0.1253
P.L   = 0.1528;                 % m, pivot to centre of mass
P.I   = 0.0206;                 % kg m^2 about the pivot
P.I_w = 5.0e-5;                 % kg m^2, reaction wheel
P.g   = 9.81;
P.MgL = P.M*P.g*P.L;            % N m/rad

% motor: iPower GM2804 + AS5048A on a 3S pack
P.Kv    = 168;                  % rpm/V
P.R     = 9.0;                  % ohm, to be confirmed by measurement
P.Kt    = 60/(2*pi*P.Kv);       % N m/A
P.V_bus = 11.1;                 % V nominal, 9.0 (empty) to 12.6 (full)
P.I_max = 1.5;                  % A, current limit set in SimpleFOC
P.tau_stall = P.Kt*min(P.V_bus/P.R, P.I_max);   % N m
P.w_noload  = P.V_bus/P.Kt;                     % rad/s

% loop
P.f_ctrl      = 200;            % Hz
P.delay       = 3;              % control periods of measurement lag (15 ms)
P.angle_noise = deg2rad(0.05);  % rad rms
P.gyro_noise  = deg2rad(0.05);  % rad/s rms
P.theta_fall  = deg2rad(15);    % a run counts as a fall beyond this tilt

% controller:  tau = Kp*(theta - b) + Kd*theta_dot + Kw*w_wheel,   b_dot = -kb*w_wheel
% tuned gains (Bayesian optimisation over 16 randomised cubes), as in svarog_controller.h
P.Kp = 4.00;  P.Kd = 0.864;  P.Kw = 3.2e-4;  P.kb = 6.8e-5;
% hand-tuned gains: Kp and Kd from wn = 15 rad/s, zeta = 0.8; Kw and kb set by hand
P.hand = struct('Kp', 5.825, 'Kd', 0.4944, 'Kw', 5e-4, 'kb', 3e-5);

if nargout == 0
    fprintf('M %.3f kg   L %.1f mm   I %.4f kg m^2   I_w %.1e kg m^2\n', P.M, 1e3*P.L, P.I, P.I_w);
    fprintf('MgL %.3f N m/rad   unstable pole %.1f 1/s   doubling time %.0f ms\n', ...
        P.MgL, sqrt(P.MgL/P.I), 1e3*log(2)/sqrt(P.MgL/P.I));
    fprintf('Kt %.4f N m/A   stall %.2f A, %.3f N m at %.1f V   no-load %.0f rpm\n', ...
        P.Kt, P.tau_stall/P.Kt, P.tau_stall, P.V_bus, P.w_noload*60/(2*pi));
end
end
