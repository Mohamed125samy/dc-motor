function P = phase2_params()
%PHASE2_PARAMS  Parameters of the Phase 2 closed-loop position-control model.
%   P = PHASE2_PARAMS() returns a struct with
%     - the Phase 1 identified motor, driver and sensor parameters
%       (Phase 1 report, Table 3), and
%     - the final PID design used on the Arduino (dc_motor_pid.ino).
%   Scripts change one field and re-simulate, e.g.  P.Kp = 12;
%   init_phase2.m copies every field to the base workspace (used by the model).

% ---- Phase 1: identified geared DC motor + L298N driver -------------------
P.R       = 4.0571;      % armature resistance              [ohm]
P.K       = 0.007420;    % Kt = Kb                          [N m/A] = [V s/rad]
P.J       = 1.0527e-6;   % equivalent inertia (motor shaft) [kg m^2]
P.B       = 2.1671e-6;   % viscous friction                 [N m s/rad]
P.La      = 0;           % armature inductance (neglected)  [H]
P.N       = 374/11;      % gear ratio CPR/PPR = 34          [-]
P.Kdr     = 10/255;      % driver gain                      [V/PWM]
P.DZ_lo   = -45;         % dead zone: reverse breakaway     [PWM]
P.DZ_hi   =  55;         % dead zone: forward breakaway     [PWM]
P.PWM_max = 255;         % driver saturation (8-bit PWM)    [PWM]

% ---- Sensor (quadrature encoder on the motor shaft) -----------------------
P.ENC_DEC = 4;                 % x4 decoding (every edge of A and B)
P.CPR     = 374*P.ENC_DEC;     % output-shaft counts per revolution
P.Ks      = P.CPR/360;         % encoder gain                [counts/deg]
P.q_cnt   = 1;                 % encoder / set-point quantization [counts]
P.q_pwm   = 1;                 % PWM resolution (analogWrite)     [PWM]

% ---- Controller (runs on the Arduino every Ts) -----------------------------
P.Ts      = 0.01;        % sample period                    [s]
%  PID zeros at -30 and -0.5 1/s with Kd = 0.28 (zeros_design.m):
%  Kp = Kd*(30 + 0.5),  Ki = Kd*30*0.5
P.Kp      = 8.54;        % proportional gain                [PWM/deg]
P.Ki      = 4.2;         % integral gain                    [PWM/(deg s)]
P.Kd      = 0.28;        % derivative gain                  [PWM s/deg]
P.Nf      = 250;         % derivative filter coefficient    [rad/s]
P.DZC_fwd = 50;          % dead-zone compensation, forward  [PWM] (~90 % of 55)
P.DZC_rev = 40;          % dead-zone compensation, reverse  [PWM] (~90 % of 45)

% ---- Initial condition -------------------------------------------------------
P.theta0_deg = 0;        % initial output-shaft angle       [deg]
end
