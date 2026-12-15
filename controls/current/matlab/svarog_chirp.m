function inj = svarog_chirp(P, T, amp, f0, f1)
% Test signal for the chirp test: a sine torque whose frequency sweeps f0 -> f1 Hz over T s.
% Defaults are the ones used for tuning: 0.008 N m, 0.5 to 5 Hz in 12 s.
if nargin < 2, T = 12; end
if nargin < 3, amp = 0.008; end
if nargin < 4, f0 = 0.5; end
if nargin < 5, f1 = 5; end
t = (0:round(T*P.f_ctrl)-1)'/P.f_ctrl;
inj = amp*sin(2*pi*(f0*t + (f1 - f0)*t.^2/(2*T)));
end
