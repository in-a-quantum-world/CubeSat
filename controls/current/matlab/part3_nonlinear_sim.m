%% Part 3: nonlinear simulation with the motor model, noise and lag
clear; clc; close all
P = svarog_params();
G = {P.hand, P};  names = {'hand-tuned', 'tuned'};
show = @(name, M) fprintf('%-11s rms %.3f deg  settle %.2f s  peak %.3f N m  %4.0f rpm  %.2f W%s\n', ...
    name, M.rms, M.settle, M.peak_tau, M.peak_rpm, M.power, repmat('  FELL', M.fell));
show2 = @(name, M) fprintf('%-11s rms %.3f deg  peak %.3f N m  mean %4.0f rpm  %.2f W%s\n', ...
    name, M.rms, M.peak_tau, M.mean_rpm, M.power, repmat('  FELL', M.fell));

%% recover from a 1 deg tilt
fprintf('recover from 1 deg\n');  Rs = cell(1, 2);
for k = 1:2, Rs{k} = svarog_simulate(P, 'gains', G{k}, 'T', 3);  show(names{k}, svarog_metrics(Rs{k})); end
plot_runs(Rs, names, P, 'recover from 1 deg');

%% knock of 8 deg/s from upright
fprintf('knock of 8 deg/s\n');
for k = 1:2, Rs{k} = svarog_simulate(P, 'gains', G{k}, 'theta0', 0, 'omega0', deg2rad(8), 'T', 3);  show(names{k}, svarog_metrics(Rs{k})); end
plot_runs(Rs, names, P, 'knock of 8 deg/s');

%% hold with the centre of mass 1 mm off to the side
fprintf('1 mm centre-of-mass offset\n');
for k = 1:2, Rs{k} = svarog_simulate(P, 'gains', G{k}, 'theta0', 0, 'e_off', 0.001, 'T', 8);  show2(names{k}, svarog_metrics(Rs{k})); end
plot_runs(Rs, names, P, sprintf('1 mm offset: the cube leans to %.2f deg and the wheel slows down', -atand(0.001/P.L)));

%% chirp test: 0.008 N m sine on the motor command, 0.5 to 5 Hz in 12 s
fprintf('chirp test\n');  inj = svarog_chirp(P);
for k = 1:2, Rs{k} = svarog_simulate(P, 'gains', G{k}, 'theta0', 0, 'inj', inj, 'T', 12);  show2(names{k}, svarog_metrics(Rs{k})); end
plot_runs(Rs, names, P, 'chirp test');

%% largest tilt and knock the tuned gains recover from, against battery voltage
fprintf('\n   V    tilt (deg)   knock (deg/s)\n');
for V = [9.0 11.1 12.6]
    Q = P;  Q.V_bus = V;
    tilt  = largest(@(x) svarog_simulate(Q, 'theta0', deg2rad(x), 'T', 5, 'noise', false), 0.1, 5);
    knock = largest(@(x) svarog_simulate(Q, 'theta0', 0, 'omega0', deg2rad(x), 'T', 5, 'noise', false), 1, 30);
    fprintf('%5.1f   %6.2f       %6.1f\n', V, tilt, knock);
end

%% Monte Carlo: tuned gains on 200 randomised cubes, recover from 1 deg
%  Same ranges as sample_plants() in tuning/svarog_tune3.py. The 2,000-cube study is in results/monte_carlo.
rng(1);  N = 200;  fell = false(N, 1);  Vb = zeros(N, 1);
u = @(lo, hi) lo + (hi - lo)*rand;
for k = 1:N
    Q = P;
    Q.M = P.M*u(0.90, 1.15);  Q.L = P.L*u(0.90, 1.10);
    Q.I = (P.I - P.M*P.L^2)*u(0.8, 1.2) + Q.M*Q.L^2;  Q.MgL = Q.M*Q.g*Q.L;
    Q.I_w = P.I_w*u(0.8, 1.2);  Q.Kv = P.Kv*u(0.95, 1.05);  Q.Kt = 60/(2*pi*Q.Kv);
    Q.R = P.R*u(0.9, 1.25);  Q.V_bus = u(9.0, 12.6);
    Q.angle_noise = P.angle_noise*u(0.5, 2.0);  Q.gyro_noise = P.gyro_noise*u(0.5, 4.0);
    Q.delay = randi([2 4]);
    R = svarog_simulate(Q, 'gains', P, 'e_off', u(-0.001, 0.001), 'T', 6, 'seed', k);
    fell(k) = R.fell;  Vb(k) = Q.V_bus;
end
fprintf('\nMonte Carlo: %d of %d fell; %d of the falls were below 10.5 V\n', sum(fell), N, sum(fell & Vb < 10.5));
figure; histogram(Vb(~fell), 9:0.4:12.6); hold on; histogram(Vb(fell), 9:0.4:12.6); grid on
xlabel('battery voltage (V)'); ylabel('cubes'); legend('recovered', 'fell'); title('recover from 1 deg, 200 randomised cubes')

%% helpers
function x = largest(run, lo, hi)
% largest x in [lo, hi] for which run(x) does not fall, by bisection
for it = 1:12
    mid = (lo + hi)/2;
    R = run(mid);
    if R.fell, hi = mid; else, lo = mid; end
end
x = lo;
end

function plot_runs(Rs, names, P, ttl)
figure; ax = gobjects(3, 1);
for i = 1:3, ax(i) = subplot(3, 1, i); hold(ax(i), 'on'); grid(ax(i), 'on'); end
for j = 1:numel(Rs)
    plot(ax(1), Rs{j}.t, Rs{j}.theta, 'LineWidth', 1.4, 'DisplayName', names{j});
    plot(ax(2), Rs{j}.t, Rs{j}.rpm,   'LineWidth', 1.4);
    plot(ax(3), Rs{j}.t, Rs{j}.tau,   'LineWidth', 1.4);
end
plot(ax(3), Rs{1}.t([1 end]), [1; 1]*[P.tau_stall -P.tau_stall], 'r--');
ylabel(ax(1), 'tilt (deg)'); ylabel(ax(2), 'wheel (rpm)'); ylabel(ax(3), '\tau (N m)'); xlabel(ax(3), 't (s)')
legend(ax(1), names, 'Location', 'best'); title(ax(1), ttl)
end
