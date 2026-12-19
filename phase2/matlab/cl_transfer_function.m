%% CL_TRANSFER_FUNCTION  Closed-loop transfer function by block-diagram reduction
%  Phase 2, report item 9.
%  1. plant G(s) seen by the PID (Phase 1 model + driver + rad->deg)
%  2. reduction of the loop to T(s) = theta(s)/R(s) (ideal PID by hand, then
%     with the derivative filter)
%  3. poles, zeros, damping, stability margins (continuous and discrete, Ts = 10 ms)
%  4. verification: full Simulink block diagram in "linear mode" (dead zone,
%     saturation and quantization switched off) vs the reduced transfer function.
clear; clc;
P = phase2_params();
is_octave = exist('OCTAVE_VERSION', 'builtin') ~= 0;
if is_octave, pkg load control; end

%% 1. Plant seen by the controller  [deg / PWM]
a = (P.R*P.B + P.K^2)/(P.R*P.J);        % mechanical pole           [1/s]
b = P.K/(P.N*P.R*P.J);                  % Phase 1 gain              [rad/(V s^2)]
g = P.Kdr*(180/pi)*b;                   % gain from PWM to degrees  [deg/(PWM s^2)]
fprintf('Phase 1 motor:     theta_o(s)/Va(s) = %.2f / [s (s + %.2f)]   [rad/V]\n', b, a);
fprintf('Plant for the PID: G(s) = Kdr (180/pi) theta_o/Va = %.2f / [s (s + %.2f)]   [deg/PWM]\n', g, a);
s = tf('s');
G = g/(s*(s + a));

%% 2. Controller and feedback path
%  input transducer Ks and encoder Ks (counts), error converted back with 1/Ks:
%  H(s) = Ks * (1/Ks) = 1  -> unity feedback in degrees
C = P.Kp + P.Ki/s + P.Kd*P.Nf*s/(s + P.Nf);

%% 3a. Hand reduction with the ideal PID (N -> inf):
%   T(s) = C G/(1 + C G) = g (Kd s^2 + Kp s + Ki) / (s^3 + (a + g Kd) s^2 + g Kp s + g Ki)
num_id = g*[P.Kd, P.Kp, P.Ki];
den_id = [1, a + g*P.Kd, g*P.Kp, g*P.Ki];
T_id = tf(num_id, den_id);
fprintf('\nT(s) (ideal PID) = (%.3f s^2 + %.2f s + %.2f) / (s^3 + %.3f s^2 + %.2f s + %.2f)\n', ...
    num_id, den_id(2:end));
p_id = roots(den_id); z_id = roots(num_id);
fprintf('  poles: %s\n', mat2str(p_id.', 4));
fprintf('  zeros: %s\n', mat2str(z_id.', 4));
cp = p_id(abs(imag(p_id)) > 1e-9);
if ~isempty(cp)
    wn = abs(cp(1)); zeta = -real(cp(1))/wn;
    fprintf('  complex pair: wn = %.2f rad/s, zeta = %.3f\n', wn, zeta);
end
fprintf('  DC gain T(0) = %.4f (plant integrator + PID integrator: type-2 loop, zero steady-state error to a step)\n', dcgain(T_id));

%% 3b. With the derivative filter N (as implemented in the block and on the Arduino)
T = feedback(C*G, 1);
[nT, dT] = tfdata(minreal(T), 'v');
fprintf('\nT(s) with filter N = %g (4th order):\n  num = %s\n  den = %s\n', P.Nf, mat2str(nT, 5), mat2str(dT, 5));
fprintf('  poles: %s\n', mat2str(pole(T).', 4));

%% 4. Stability margins
[Gm, Pm, ~, Wcp] = margin(C*G);
fprintf('\nContinuous loop L = C G: PM = %.1f deg at %.1f rad/s, GM = %s\n', Pm, Wcp, num2str(20*log10(Gm)));
z = tf('z', P.Ts);
Cd = P.Kp + P.Ki*P.Ts/(z - 1) + P.Kd*P.Nf*(z - 1)/((1 + P.Nf*P.Ts)*z - 1);   % FE integrator, BE filter
Gd = c2d(G, P.Ts, 'zoh');
[Gmd, Pmd, Wcgd, Wcpd] = margin(Cd*Gd);
fprintf('Discrete loop (Ts = %g s, ZOH): PM = %.1f deg at %.1f rad/s, GM = %.1f dB at %.1f rad/s\n', ...
    P.Ts, Pmd, Wcpd, 20*log10(Gmd), Wcgd);
Td = feedback(Cd*Gd, 1);

%% 5. Verification against the full Simulink block diagram (linear mode)
amp = 90; t_step = 0.1; t_end = 2;
[y_c, t_c] = step(amp*T, t_end);
[y_d, t_d] = step(amp*Td, t_end);
have_model = ~is_octave && exist('dc_motor_closed_loop', 'file') == 4;
if have_model
    PL = P;                                   % switch the nonlinear blocks off
    PL.DZ_lo = 0; PL.DZ_hi = 0; PL.DZC_fwd = 0; PL.DZC_rev = 0;
    PL.PWM_max = Inf; PL.q_cnt = 1e-9; PL.q_pwm = 1e-9;
    res = simulate_closed_loop(PL, [0 0; t_step - P.Ts/2 amp], t_step + t_end);
    sel = res.t >= t_step - 1e-9;
    ts_sim = res.t(sel) - t_step; th_sim = res.theta(sel);
    n = min(numel(th_sim), numel(y_d));
    fprintf('\nVerification: max |Simulink(linear mode) - T(z) step| = %.2e deg over %d samples\n', ...
        max(abs(th_sim(1:n) - y_d(1:n))), n);
    figure('Name', 'Block-diagram reduction check');
    plot(ts_sim, th_sim, 'LineWidth', 2); hold on;
    stairs(t_d, y_d, '--', 'LineWidth', 1.2);
    plot(t_c, y_c, ':', 'LineWidth', 1.5); grid on;
    xlabel('time since step [s]'); ylabel('\theta [deg]');
    legend('Full Simulink block diagram (linear mode)', 'Reduced T(z) (ZOH, Ts = 10 ms)', ...
        'Reduced T(s) (continuous)', 'Location', 'southeast');
    title(sprintf('Closed-loop reduction check, %g deg step', amp));
    print('-dpng', '-r200', 'cl_tf_verification.png');
else
    fprintf('\n(Simulink model not available: run build_closed_loop_model for the verification plot.)\n');
end
