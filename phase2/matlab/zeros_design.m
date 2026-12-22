%% ZEROS_DESIGN  PID design by placing the two zeros, then sweeping Kd
%  C(s) = Kd (s + z1)(s + z2)/s   ->   Kp = Kd (z1 + z2),   Ki = Kd z1 z2
%  Run build_closed_loop_model first (the sweep runs the Simulink model).
clear; clc;
if exist('OCTAVE_VERSION', 'builtin'), pkg load control; end
z1 = 30;  z2 = 0.5;                                  % the two PID zeros [1/s]
P0 = phase2_params();
a = (P0.R*P0.B + P0.K^2)/(P0.R*P0.J);                % motor pole
g = P0.Kdr*(180/pi)*P0.K/(P0.N*P0.R*P0.J);           % plant gain
s = tf('s');  G = g/(s*(s + a));
fprintf('Motor pole a = %.2f -> z1 = 2a = %.1f (use 30); minimum damping = sqrt(a/z1) = %.3f\n', a, 2*a, sqrt(a/z1));

%% 1. Root locus: only Kd is left free
figure('Name', 'Root locus');
rlocus((s + z1)*(s + z2)/s*G);  sgrid(0.707, []);
title('Closed-loop poles for zeros at -30 and -0.5 (gain = K_d)');

%% 2. Sweep of Kd on the full closed loop (saturation, dead zone, encoder counts)
Kd_list = [0.10 0.20 0.25 0.26 0.27 0.28 0.29 0.30 0.31 0.32 0.40];
[ref, t_steps, steps] = perf_reference(P0.Ts, 3, 0.1);
z = tf('z', P0.Ts);  Gd = c2d(G, P0.Ts, 'zoh');
fprintf('\n%5s %6s %6s | %6s %6s | %7s %7s %9s | %s\n', 'Kd', 'Kp', 'Ki', 'PM', 'GM', 'max OS', 'max ts', 'max |ess|', 'meets all');
for Kd = Kd_list
    P = P0;  P.Kd = Kd;  P.Kp = Kd*(z1 + z2);  P.Ki = Kd*z1*z2;
    C = P.Kp + P.Ki*P.Ts/(z - 1) + P.Kd*P.Nf*(z - 1)/((1 + P.Nf*P.Ts)*z - 1);
    [Gm, Pm] = margin(C*Gd);  Gm = 20*log10(Gm);
    res = simulate_closed_loop(P, ref, t_steps(end) + 3);
    M = matrix_metrics(res.t, res.y, steps, t_steps, 3, 2, 1/P.Ks);
    os = max([M.os_pct]);  ts = [M.ts];  ess = max(abs([M.ess]));
    if any(isnan(ts)), ts = Inf; else, ts = max(ts); end      % NaN = did not settle in 3 s
    ok = Pm >= 45 && Gm >= 10 && os <= 5 && ts <= 0.5 && ess <= 0.5;
    if ok, txt = 'yes'; else, txt = 'no'; end
    fprintf('%5.2f %6.2f %6.2f | %6.1f %6.1f | %6.1f%% %6.2fs %8.2f  | %s\n', Kd, P.Kp, P.Ki, Pm, Gm, os, ts, ess, txt);
end
