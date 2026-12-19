%% 1. Fixed Bench Constants (Measured Directly on Hardware)
CPR   = 374;
PPR   = 11;
N     = CPR / PPR;          % Gear ratio = 34
Ks    = CPR / 360;          % Encoder constant = 1.0389 counts/deg
Kdr   = 10 / 255;           % Measured driver gain = 0.03922 V/PWM (V_255 = 10 V)
V_max = 10;                 % Measured L298N saturation ceiling [V]
La    = 0;                  % Neglected armature inductance [H]

%% 2. Calculated Initial Guesses (From R_a = 8.5 Ohm, V_150 = 8 V, RPM_150 = 168.63, Ia = 0.06 A)
R = 8.5;                    % Armature resistance [Ohm]
K = 0.012475;               % Kt = Kb = K [N*m/A or V*s/rad]
J = 2.2293e-6;              % Equivalent rotor inertia [kg*m^2]
B = 1.2467e-6;              % Viscous friction coefficient [N*m*s/rad]

%% 3. Load & Preprocess CSV Logs onto Uniform 10 ms Grid (Zero-Phase Smoothed rad/s & rad)
files = {'est1.csv', 'est2.csv', 'val1.csv', 'val2.csv'};
names = {'est1', 'est2', 'val1', 'val2'};

for k = 1:4
    raw    = readmatrix(files{k});
    t_raw  = raw(:,1);
    u_raw  = raw(:,2);
    th_raw = raw(:,3);

    t_u    = (0:0.01:2.50)';
    t_step = t_raw(find(u_raw > 0, 1, 'first'));
    u_u    = zeros(size(t_u));
    u_u(t_u >= t_step) = max(u_raw);

    th_u   = interp1(t_raw, th_raw, t_u, 'linear', 'extrap');

    % Convert output shaft angle from degrees to radians (zero-referenced before step)
    th_rad = (th_u - th_u(1)) * (pi / 180);
    th_rad(t_u < t_step) = 0;

    w_u    = gradient(th_u, 0.01) * (pi / 180);
    w_u(t_u < t_step) = 0;

    w_filt = max(0, smoothdata(w_u, 'movmean', 7));
    w_filt(t_u < t_step) = 0;

    assignin('base', ['t_'  names{k}], t_u);
    assignin('base', ['u_'  names{k}], u_u);
    assignin('base', ['w_'  names{k}], w_filt);
    assignin('base', ['th_' names{k}], th_rad);
end