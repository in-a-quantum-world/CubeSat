%% Part 1: one-axis model
%  I*theta_ddot = M*g*L*sin(theta) - tau        (cube and stand, moments about the pivot)
%  I_w*w_dot    = tau                           (reaction wheel)
clear; clc; close all
P = svarog_params();
svarog_params();

%% linearisation error
th = deg2rad(0.5:0.5:30);
figure; plot(rad2deg(th), 100*(th - sin(th))./sin(th), 'LineWidth', 1.5); grid on
xlabel('tilt (deg)'); ylabel('error of sin\theta \approx \theta (%)')

%% open loop, no controller
p = sqrt(P.MgL/P.I);
[t1, x1] = ode45(@(t,x) [x(2); P.MgL*sin(x(1))/P.I], [0 0.6], [deg2rad(1); 0]);
[t2, x2] = ode45(@(t,x) [x(2); P.MgL*x(1)/P.I],      [0 0.6], [deg2rad(1); 0]);
figure; plot(t1, rad2deg(x1(:,1)), t2, rad2deg(x2(:,1)), '--', 'LineWidth', 1.5); grid on
ylim([0 90]); xlabel('t (s)'); ylabel('tilt (deg)'); legend('nonlinear', 'linear', 'Location', 'northwest')
title(sprintf('no control: e^{+%.1f t}, doubling every %.0f ms', p, 1000*log(2)/p))

%% state space, states [theta; theta_dot; w_wheel], input tau
A = [0 1 0; P.MgL/P.I 0 0; 0 0 0];  B = [0; -1/P.I; 1/P.I_w];
disp('open-loop eigenvalues'); disp(eig(A))

%% what the motor can hold: gravity torque against stall torque
for V = [9.0 11.1 12.6]
    tau_stall = P.Kt*min(V/P.R, P.I_max);
    fprintf('%4.1f V: stall torque %.3f N m, static holding limit %.1f deg\n', V, tau_stall, asind(tau_stall/P.MgL));
end
