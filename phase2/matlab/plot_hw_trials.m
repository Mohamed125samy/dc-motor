%% PLOT_HW_TRIALS  Hardware tuning-trial graphs (Phase 2, item 6) from the GUI export
%  1. In motor_gui.html run the four trials ("Tuning trial" tab, presets
%     Trial 1..4, step 0 -> 90 deg) and click "Export trials (CSV)".
%  2. Save it as phase2/data/hardware/hw_trials.csv (or change trials_file below) and run.  One graph per trial with
%     Kp, Ki, Kd, steady-state error, rise time, overshoot and settling time.
clear; clc;
trials_file = fullfile('..', 'data', 'hardware', 'hw_trials.csv');   % <-- file exported by the GUI
D = read_gui_csv(trials_file);
c = D.col;
ids = unique(D.data(:, c.trial))';
Ks = 1496/360;                       % x4 decoding (change if you use x1: 374/360)
figure('Name', 'Hardware tuning trials');
nr = ceil(numel(ids)/2);
fprintf('%3s %6s %6s %6s %7s | %8s %7s %7s %7s\n', '#', 'Kp', 'Ki', 'Kd', 'comp', 'ess[deg]', 'tr [s]', 'OS [%]', 'ts [s]');
for j = 1:numel(ids)
    sel = D.data(:, c.trial) == ids(j);
    d = D.data(sel, :);
    th0 = d(1, c.theta0_deg); th1 = d(1, c.theta1_deg);
    m = step_metrics(d(:, c.t_since_step_s), d(:, c.angle_deg), th0, th1, 0, 2, 1/Ks);
    fprintf('%3d %6g %6g %6g %3g/%-3g | %8.2f %7.3f %7.1f %7.2f\n', ids(j), d(1, c.Kp), d(1, c.Ki), d(1, c.Kd), ...
        d(1, c.comp_fwd), d(1, c.comp_rev), m.ess, m.tr, m.os_pct, m.ts);
    subplot(nr, 2, j);
    stairs(d(:, c.t_since_step_s), d(:, c.setpoint_deg), '--'); hold on;
    plot(d(:, c.t_since_step_s), d(:, c.angle_deg), 'LineWidth', 1.8); grid on;
    xlabel('time since step [s]'); ylabel('\theta [deg]');
    title({sprintf('Trial %d: K_p=%g, K_i=%g, K_d=%g, comp %g/%g', ids(j), d(1, c.Kp), d(1, c.Ki), d(1, c.Kd), ...
        d(1, c.comp_fwd), d(1, c.comp_rev)), sprintf('e_{ss}=%.2f deg, t_r=%.3f s, OS=%.1f %%, t_s=%.2f s', ...
        m.ess, m.tr, m.os_pct, m.ts)});
end
print('-dpng', '-r200', 'hw_trials.png');
fprintf('Wrote hw_trials.png\n');
