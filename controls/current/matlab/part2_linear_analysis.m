%% Part 2: transfer function, poles and controller design on the linear model
clear; clc; close all
P = svarog_params();
s = tf('s');

%% plant and open-loop poles
Gp = -1/(P.I*s^2 - P.MgL);
disp('open-loop poles'); disp(pole(Gp))
figure; pzmap(Gp); grid on; title('one pole in the right half plane')

%% closed loop with PD only:  I s^2 + Kd s + (Kp - MgL) = 0
Kd = P.hand.Kd;
figure; hold on; grid on
for Kp = [0.6 1.0 P.MgL 2 4 P.hand.Kp]
    r = roots([P.I, Kd, Kp - P.MgL]);
    plot(real(r), imag(r), 'x', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', sprintf('Kp = %.2f', Kp));
end
legend('Location', 'southwest'); xlabel('Re s'); ylabel('Im s')
title(sprintf('PD only: closed-loop poles as Kp increases (MgL = %.2f)', P.MgL))

%% hand-tuned Kp and Kd from a natural frequency and damping ratio
wn = 15;  zeta = 0.8;
Kp = P.I*wn^2 + P.MgL;  Kd = 2*zeta*P.I*wn;
Gcl = (Kp + Kd*s)/(P.I*s^2 + Kd*s + (Kp - P.MgL));
fprintf('wn %.0f  zeta %.1f  ->  Kp %.3f  Kd %.4f\n', wn, zeta, Kp, Kd);
disp('closed-loop poles, PD only'); disp(pole(Gcl))
figure; step(Gcl, 1); grid on

%% why PD is not enough: the wheel
%  With tau = Kp*theta + Kd*theta_dot the wheel speed is never fed back, so any constant
%  disturbance (a centre-of-mass offset) keeps the wheel accelerating until the motor runs out of voltage.
%  Adding Kw*w_wheel gives  I I_w s^3 + (Kd I_w - I Kw) s^2 + I_w (Kp - MgL) s + MgL Kw = 0,
%  which is stable for  Kp > MgL,  Kd > 0,  0 < Kw < Kd I_w (Kp - MgL) / (I Kp).
names = {'hand-tuned', 'tuned'};  G = {P.hand, P};
for k = 1:2
    g = G{k};
    Kw_max = g.Kd*P.I_w*(g.Kp - P.MgL)/(P.I*g.Kp);
    fprintf('%-10s Kw %.1e, limit %.2e, Kw is %.0f %% of the limit\n', names{k}, g.Kw, Kw_max, 100*g.Kw/Kw_max);
end

%% full controller with the balance-point loop  b_dot = -kb*w_wheel
%  I I_w s^4 + (Kd I_w - I Kw) s^3 + (I_w (Kp - MgL) - I Kp kb) s^2 + MgL Kw s + MgL Kp kb = 0
figure; hold on; grid on
for k = 1:2
    g = G{k};
    c = [P.I*P.I_w, g.Kd*P.I_w - P.I*g.Kw, P.I_w*(g.Kp - P.MgL) - P.I*g.Kp*g.kb, P.MgL*g.Kw, P.MgL*g.Kp*g.kb];
    r = roots(c);
    fprintf('%-10s closed-loop poles:', names{k}); fprintf('  %.3g%+.3gi', [real(r) imag(r)]'); fprintf('\n');
    plot(real(r), imag(r), 'x', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', names{k});
end
legend('Location', 'northwest'); xlabel('Re s'); ylabel('Im s'); title('closed-loop poles, full controller')

%% where the cube settles with a sideways centre-of-mass offset
%  The balance-point loop moves the setpoint until the wheel stops ramping, which is
%  where the centre of mass is over the pivot: theta = -atan(e/L).
e = 0.001;
fprintf('1 mm offset: the cube settles at %.3f deg\n', -atand(e/P.L));
