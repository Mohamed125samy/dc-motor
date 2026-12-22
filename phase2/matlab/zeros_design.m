%% ZEROS_DESIGN  PID design with two zeros and a sweep of Kd (report Section 4.5)
%  C(s) = Kd (s + z1)(s + z2)/s   ->   Kp = Kd (z1 + z2),   Ki = Kd z1 z2
%  Run build_closed_loop_model first: the sweep runs the Simulink model.
clear; clc;
if exist('OCTAVE_VERSION', 'builtin'), pkg load control; end
P0 = phase2_params();
a = (P0.R*P0.B + P0.K^2)/(P0.R*P0.J);                % motor pole                [1/s]
g = P0.Kdr*(180/pi)*P0.K/(P0.N*P0.R*P0.J);           % plant gain   G(s) = g/(s(s + a))
s = tf('s');  G = g/(s*(s + a));

%% Step 1: large zero. zeta = (a + g Kd)/(2 sqrt(g Kd z1)) is smallest at g Kd = a
z1 = 30;
zeta5 = -log(0.05)/sqrt(pi^2 + log(0.05)^2);         % 5 % overshoot of a pole pair
fprintf('Step 1: a = %.2f, zeta for 5 %% = %.3f -> z1 <= a/zeta^2 = %.1f;  z1 = 30: smallest zeta = %.3f\n', ...
    a, zeta5, a/zeta5^2, sqrt(a/z1));

%% Step 2: small zero. The overshoot tail and two encoder counts must fit in the 2 % band
z2 = 0.5;
tail = 100*a/(g*P0.Kd*z1);  two = 100*(2/P0.Ks)/45;  % [% per unit of z2], [% of the 45 deg step]
fprintf('Step 2: tail = %.2f %% x z2, two counts = %.2f %% -> z2 <= %.2f\n', tail, two, (2 - two)/tail);

figure('Name', 'Root locus');
rlocus((s + z1)*(s + z2)/s*G);  sgrid(0.707, []);
title('Closed-loop poles for zeros at -30 and -0.5 (gain = K_d)');

%% Step 3: sweep of Kd on the full closed loop (saturation, dead zone, encoder counts)
Kd_list = [0.10 0.20:0.01:0.34 0.40 0.50];
[ref, t_steps, steps] = perf_reference(P0.Ts, 3, 0.1);
z = tf('z', P0.Ts);  Gd = c2d(G, P0.Ts, 'zoh');
good = zeros(0, 2);                                  % [Kd, settling time] that meet everything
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
    if ok, txt = 'yes'; good(end + 1, :) = [Kd ts]; else, txt = 'no'; end %#ok<SAGROW>
    fprintf('%5.2f %6.2f %6.2f | %6.1f %6.1f | %6.1f%% %6.2fs %8.2f  | %s\n', Kd, P.Kp, P.Ki, Pm, Gm, os, ts, ess, txt);
end

%% Step 4: the value with the shortest settling time, and the other two gains
if isempty(good)
    disp('No value of Kd meets every requirement.');
else
    [~, k] = min(good(:, 2));  Kd = good(k, 1);
    fprintf('\nMeets everything: Kd = %.2f to %.2f. Shortest settling time: Kd = %.2f (%.2f s)\n', ...
        min(good(:, 1)), max(good(:, 1)), Kd, good(k, 2));
    fprintf('Kp = Kd*(z1 + z2) = %.2f,   Ki = Kd*z1*z2 = %.2f\n', Kd*(z1 + z2), Kd*z1*z2);
end
