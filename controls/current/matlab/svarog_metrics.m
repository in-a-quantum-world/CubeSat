function M = svarog_metrics(R, band)
% Summary of one run from svarog_simulate.
%   rms      rms tilt, deg
%   settle   time after which the tilt stays within +/- band (deg) of where it ends up, s
%   peak_tau (N m), peak_rpm, mean_rpm, power (mean, W), sat_frac, fell
if nargin < 2, band = 0.1; end
th = R.theta;  t = R.t;
M.fell = R.fell;
M.rms  = sqrt(mean(th.^2));
n_last = min(numel(t), 200);
th_end = mean(th(end-n_last+1:end));               % the cube's own balance point
out = find(abs(th - th_end) > band, 1, 'last');
if R.fell || (~isempty(out) && out == numel(t))
    M.settle = NaN;
elseif isempty(out)
    M.settle = 0;
else
    M.settle = t(out + 1);
end
M.peak_tau = max(abs(R.tau));
M.peak_rpm = max(abs(R.rpm));
M.mean_rpm = mean(abs(R.rpm));
M.power    = mean(R.power);
M.sat_frac = mean(R.sat);
end
