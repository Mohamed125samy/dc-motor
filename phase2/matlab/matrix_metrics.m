function M = matrix_metrics(t, y, steps, t_steps, t_hold, band_pct, min_band)
%MATRIX_METRICS  Metrics of each step of the performance-matrix sequence.
%   M(k) = step_metrics on the window [t_steps(k), t_steps(k) + t_hold).
M = struct('from', {}, 'to', {}, 'os_pct', {}, 'ts', {}, 'tr', {}, 'tp', {}, 'ess', {}, 'band', {}, 'peak', {});
for k = 1:size(steps, 1)
    sel = t >= t_steps(k) - 1e-9 & t < t_steps(k) + t_hold - 1e-9;
    m = step_metrics(t(sel), y(sel), steps(k, 1), steps(k, 2), t_steps(k), band_pct, min_band);
    m.from = steps(k, 1); m.to = steps(k, 2);
    M(k) = orderfields(m, M);
end
end
