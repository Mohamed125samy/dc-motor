%% TUNING_TRIALS_SIM  Four tuning trials in simulation (Phase 2, item 6 / 9)
%  Step 0 -> 90 deg with: P only, PD, PID, PID + dead-zone compensation (final).
%  The same four presets are in the GUI ("Presets" list) for the hardware trials.
clear; clc;
P0 = phase2_params();
trials = { ...
    'Trial 1: P only',                 P0.Kp, 0,     0,     0,  0;
    'Trial 2: PD',                     P0.Kp, 0,     P0.Kd, 0,  0;
    'Trial 3: PID (no compensation)',  P0.Kp, P0.Ki, P0.Kd, 0,  0;
    'Trial 4: PID + dead-zone comp.',  P0.Kp, P0.Ki, P0.Kd, P0.DZC_fwd, P0.DZC_rev};
th0 = 0; th1 = 90; t_step = 0.1; t_rec = 3;
figure('Name', 'Tuning trials (simulation)');
fprintf('%-32s %5s %5s %5s %7s | %8s %7s %7s %7s\n', 'trial', 'Kp', 'Ki', 'Kd', 'comp', 'ess[deg]', 'tr [s]', 'OS [%]', 'ts [s]');
for k = 1:size(trials, 1)
    P = P0;
    [P.Kp, P.Ki, P.Kd, P.DZC_fwd, P.DZC_rev] = trials{k, 2:6};
    res = simulate_closed_loop(P, [0 th0; t_step - P.Ts/2 th1], t_step + t_rec);
    m = step_metrics(res.t, res.y, th0, th1, t_step, 2, 1/P.Ks);
    fprintf('%-32s %5g %5g %5g %3g/%-3g | %8.2f %7.3f %7.1f %7.2f\n', trials{k, 1}, P.Kp, P.Ki, P.Kd, ...
        P.DZC_fwd, P.DZC_rev, m.ess, m.tr, m.os_pct, m.ts);
    subplot(2, 2, k);
    stairs(res.t - t_step, res.r, '--'); hold on;
    plot(res.t - t_step, res.y, 'LineWidth', 1.8); grid on;
    xlim([-0.1 t_rec]); xlabel('time since step [s]'); ylabel('\theta [deg]');
    title({trials{k, 1}, sprintf('K_p=%g K_i=%g K_d=%g  OS=%.1f%%  t_s=%.2fs  e_{ss}=%.2f', ...
        P.Kp, P.Ki, P.Kd, m.os_pct, m.ts, m.ess)});
end
print('-dpng', '-r200', 'tuning_trials_sim.png');
