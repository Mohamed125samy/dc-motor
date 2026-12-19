%% COMPARE_HW_SIM  Performance matrix: simulation vs hardware, side by side (item 8)
%  1. On the bench, run "Run matrix test" in motor_gui.html and click
%     "Export matrix data (CSV)".
%  2. Save it as phase2/data/hardware/hw_matrix.csv (or change hw_file below) and run.  The simulation is run with
%     the SAME gains, compensation and hold time that were active on the
%     Arduino (read from the CSV header).
clear; clc;
hw_file = fullfile('..', 'data', 'hardware', 'hw_matrix.csv');   % <-- file exported by the GUI
D = read_gui_csv(hw_file);
if ~isempty(strfind(D.source, 'SIMULATED'))
    warning('%s was recorded in GUI DEMO mode - it is NOT hardware data.', hw_file);
end
P = phase2_params();
map = {'Kp', 'Kp'; 'Ki', 'Ki'; 'Kd', 'Kd'; 'N', 'Nf'; 'comp_fwd', 'DZC_fwd'; 'comp_rev', 'DZC_rev'};
for k = 1:size(map, 1)
    if isfield(D.gains, map{k, 1}), P.(map{k, 2}) = D.gains.(map{k, 1}); end
end
if isfield(D.gains, 'CPR'), Ks_hw = D.gains.CPR/360; else, Ks_hw = P.Ks; end
t_hold = D.hold; if isnan(t_hold), t_hold = 3; end
band_pct = D.band_pct; if isnan(band_pct), band_pct = 2; end

% hardware metrics (times in the file are relative to each step)
c = D.col; steps = [0 45; 45 90; 90 180; 180 30];
for k = 1:4
    sel = D.data(:, c.step) == k;
    m = step_metrics(D.data(sel, c.t_since_step_s), D.data(sel, c.angle_deg), steps(k, 1), steps(k, 2), 0, band_pct, 1/Ks_hw);
    m.from = steps(k, 1); m.to = steps(k, 2);
    Mhw(k) = m; %#ok<SAGROW>
end
% simulation with the same gains
[ref, t_steps] = perf_reference(P.Ts, t_hold, 0.1);
res = simulate_closed_loop(P, ref, t_steps(end) + t_hold);
Msim = matrix_metrics(res.t, res.y, steps, t_steps, t_hold, band_pct, 1/P.Ks);
print_matrix(Msim, 'SIMULATION', Mhw, 'HARDWARE');

fid = fopen('compare_matrix.tex', 'w');
for k = 1:4
    fprintf(fid, '$%g^\\circ\\!\\to\\!%g^\\circ$ & %.1f & %.2f & %.1f & %.2f \\\\\n', steps(k, 1), steps(k, 2), ...
        Msim(k).os_pct, Msim(k).ts, Mhw(k).os_pct, Mhw(k).ts);
end
fclose(fid);

figure('Name', 'Simulation vs hardware');
for k = 1:4
    subplot(2, 2, k);
    sel = D.data(:, c.step) == k;
    ss = res.t >= t_steps(k) - 1e-9 & res.t < t_steps(k) + t_hold - 1e-9;
    plot(res.t(ss) - t_steps(k), res.y(ss), 'LineWidth', 1.6); hold on;
    plot(D.data(sel, c.t_since_step_s), D.data(sel, c.angle_deg), 'LineWidth', 1.6);
    yline(steps(k, 2), ':');
    grid on; xlim([0 min(1.5, t_hold)]);
    xlabel('time since step [s]'); ylabel('\theta [deg]');
    title(sprintf('%g\\rightarrow%g deg: OS %.1f%% / %.1f%%, t_s %.2f / %.2f s', steps(k, 1), steps(k, 2), ...
        Msim(k).os_pct, Mhw(k).os_pct, Msim(k).ts, Mhw(k).ts));
    if k == 1, legend('simulation', 'hardware', 'Location', 'southeast'); end
end
print('-dpng', '-r200', 'compare_hw_sim.png');
fprintf('Wrote compare_matrix.tex and compare_hw_sim.png\n');
