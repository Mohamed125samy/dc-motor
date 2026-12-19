%% RUN_PERFORMANCE_MATRIX  Simulated performance matrix (Phase 2, items 8-9)
%  Simulates the step tests 0->45, 45->90, 90->180, 180->30 deg in one run
%  (as the GUI does on the hardware), computes OS% and ts (2 % band, at least
%  one encoder count) and writes sim_matrix.csv, sim_matrix.tex, sim_matrix.png.
clear; clc;
P = phase2_params();
t_hold = 3; t_first = 0.1; band_pct = 2;
[ref, t_steps, steps] = perf_reference(P.Ts, t_hold, t_first);
res = simulate_closed_loop(P, ref, t_steps(end) + t_hold);
M = matrix_metrics(res.t, res.y, steps, t_steps, t_hold, band_pct, 1/P.Ks);
print_matrix(M, sprintf('SIMULATION  Kp=%g Ki=%g Kd=%g N=%g comp %g/%g', P.Kp, P.Ki, P.Kd, P.Nf, P.DZC_fwd, P.DZC_rev));

fid = fopen('sim_matrix.csv', 'w');
fprintf(fid, 'step,OS_pct,ts_s,tr_s,tp_s,ess_deg\n');
for k = 1:numel(M)
    fprintf(fid, '%g->%g,%.3f,%.4f,%.4f,%.4f,%.4f\n', M(k).from, M(k).to, M(k).os_pct, M(k).ts, M(k).tr, M(k).tp, M(k).ess);
end
fclose(fid);
fid = fopen('sim_matrix.tex', 'w');
for k = 1:numel(M)
    fprintf(fid, '$%g^\\circ\\!\\to\\!%g^\\circ$ & %.1f & %.2f \\\\\n', M(k).from, M(k).to, M(k).os_pct, M(k).ts);
end
fclose(fid);

figure('Name', 'Simulated performance matrix');
subplot(3, 1, [1 2]);
stairs(res.t, res.r, '--', 'LineWidth', 1.2); hold on;
plot(res.t, res.y, 'LineWidth', 1.8); grid on;
ylabel('\theta [deg]'); legend('set-point r', 'measured angle', 'Location', 'southeast');
title('Closed-loop simulation (Phase 1 model): 0\rightarrow45\rightarrow90\rightarrow180\rightarrow30 deg');
subplot(3, 1, 3);
stairs(res.t, res.pwm, 'LineWidth', 1.2); grid on; ylim([-270 270]);
xlabel('t [s]'); ylabel('PWM');
print('-dpng', '-r200', 'sim_matrix.png');
fprintf('Wrote sim_matrix.csv, sim_matrix.tex, sim_matrix.png\n');
