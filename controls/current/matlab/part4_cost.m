%% Part 4: the tuning cost, hand-tuned gains against tuned gains
%  The gains were tuned in Python (tuning/svarog_tune3.py) by grid search, random search and
%  Bayesian optimisation. This script rebuilds the cost on the nominal cube so the two gain
%  sets can be compared in MATLAB.
%
%  Four tests, each result divided by the hand-tuned result, then a weighted sum:
%    chirp     0.4   rms tilt while a 0.008 N m sine sweeps 0.5 to 5 Hz on the motor command
%    recovery  0.2   rms tilt after release from a 1 deg tilt
%    offset    0.2   mean wheel speed with the centre of mass 1 mm off, as a share of no-load speed
%    power     0.2   mean electrical power in the chirp test + 10 x mean power while holding upright
%  The cost has no unit. The hand-tuned gains score 1 by definition, lower is better.
clear; clc; close all
P = svarog_params();
w = [0.4 0.2 0.2 0.2];
ref = terms(P, P.hand);
tun = terms(P, P);

fprintf('%-28s %12s %12s %8s\n', '', 'hand-tuned', 'tuned', 'ratio');
lab = {'chirp rms tilt (deg)', 'recovery rms tilt (deg)', 'offset wheel-speed share', 'power (W)'};
for k = 1:4, fprintf('%-28s %12.4f %12.4f %8.2f\n', lab{k}, ref(k), tun(k), tun(k)/ref(k)); end
fprintf('%-28s %12.2f %12.2f\n', 'cost on the nominal cube', sum(w), sum(w.*tun./ref));
fprintf('\nGains            Kp      Kd      Kw        kb\n');
fprintf('hand-tuned   %6.3f  %6.4f  %.1e  %.1e\n', P.hand.Kp, P.hand.Kd, P.hand.Kw, P.hand.kb);
fprintf('tuned        %6.3f  %6.4f  %.1e  %.1e\n', P.Kp, P.Kd, P.Kw, P.kb);

figure; bar([ones(1, 4); tun./ref]'); grid on
set(gca, 'XTickLabel', {'chirp', 'recovery', 'offset', 'power'}); ylabel('result / hand-tuned result')
legend('hand-tuned', 'tuned', 'Location', 'northeast'); title('the four terms of the tuning cost, nominal cube')

function x = terms(P, g)
A = svarog_simulate(P, 'gains', g, 'theta0', 0, 'T', 12, 'inj', svarog_chirp(P), 'seed', 0);
B = svarog_simulate(P, 'gains', g, 'theta0', deg2rad(1), 'T', 3, 'seed', 1);
C = svarog_simulate(P, 'gains', g, 'theta0', 0, 'T', 8, 'e_off', 0.001, 'seed', 2);
D = svarog_simulate(P, 'gains', g, 'theta0', 0, 'T', 3, 'seed', 3);
x = [sqrt(mean(A.theta.^2)), sqrt(mean(B.theta.^2)), ...
     mean(abs(C.rpm))*2*pi/60/P.w_noload, mean(A.power) + 10*mean(D.power)];
end
