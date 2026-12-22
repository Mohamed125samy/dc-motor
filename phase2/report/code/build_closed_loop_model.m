function build_closed_loop_model()
%BUILD_CLOSED_LOOP_MODEL  Create dc_motor_closed_loop.slx - Phase 2 closed loop.
%
%   Builds the closed-loop position-control system as a block diagram (no
%   single transfer-function block), saves it next to this file, runs one
%   simulation as a smoke test and exports a PNG of the diagram.
%
%   r [deg] -> input transducer Ks -> round -> (+) -> 1/Ks -> Discrete PID (Ts = 10 ms)
%     -> dead-zone compensation -> driver saturation +/-255 -> 8-bit PWM
%     -> driver dead zone [-45,55] -> Kdr -> (+) -> 1/R -> Kt -> 1/(Js+B) -> 1/N -> 1/s -> 180/pi -> theta [deg]
%                                            ^(-)          back-EMF Kb <--'
%   theta [deg] -> encoder Ks -> quantization (1 count) -> (-) at the error sum
%
%   The motor blocks and parameters are the validated Phase 1 model.
%   Run once:   >> build_closed_loop_model
%   Requires Simulink (R2019b or newer; developed for R2024b).

mdl  = 'dc_motor_closed_loop';
here = fileparts(mfilename('fullpath'));
evalin('base', 'init_phase2');                % parameters in the base workspace

if bdIsLoaded(mdl), close_system(mdl, 0); end
slx = fullfile(here, [mdl '.slx']);
if exist(slx, 'file'), delete(slx); end
new_system(mdl);
open_system(mdl);
warnings = {};

% Main row y = 92..122, motor back-EMF row y = 160..190, sensor row y = 230..260
% ------------------------------------------------------------------ reference
blk('simulink/Sources/From Workspace', 'Setpoint r', [20 92 100 122], ...
    'VariableName', 'ref_data', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value', 'SampleTime', 'Ts');
blk('simulink/Math Operations/Gain', 'Input transducer Ks', [130 92 170 122], 'Gain', 'Ks');
blk('simulink/Discontinuities/Quantizer', 'Setpoint counts', [195 92 235 122], ...
    'QuantizationInterval', 'q_cnt');
blk('simulink/Math Operations/Sum', 'Error sum', [265 97 285 117], ...
    'IconShape', 'round', 'Inputs', '|+-');
blk('simulink/Math Operations/Gain', 'Counts to degrees', [310 92 350 122], 'Gain', '1/Ks');

% ------------------------------------------------------------------ controller
try
    pid = blk('simulink/Discrete/Discrete PID Controller', 'PID Controller', [380 87 450 127]);
catch
    pid = blk('simulink/Continuous/PID Controller', 'PID Controller', [380 87 450 127]);
end
pidParams = { ...
    'Controller', 'PID'; 'Form', 'Parallel'; 'TimeDomain', 'Discrete-time'; ...
    'SampleTime', 'Ts'; 'IntegratorMethod', 'Forward Euler'; ...
    'FilterMethod', 'Backward Euler'; 'P', 'Kp'; 'I', 'Ki'; 'D', 'Kd'; ...
    'UseFilter', 'on'; 'N', 'Nf'; 'LimitOutput', 'on'; ...
    'UpperSaturationLimit', 'PWM_max - DZC_fwd'; ...
    'LowerSaturationLimit', '-(PWM_max - DZC_rev)'; ...
    'AntiWindupMode', 'clamping'};
for k = 1:size(pidParams, 1)
    try
        set_param(pid, pidParams{k, 1}, pidParams{k, 2});
    catch err
        warnings{end+1} = sprintf('PID Controller: set "%s" to %s in the block dialog (%s)', ...
            pidParams{k, 1}, pidParams{k, 2}, err.message); %#ok<AGROW>
    end
end
dzc = blk('simulink/User-Defined Functions/Fcn', 'Dead-zone compensation', [480 92 600 122]);
expr = 'u(1) + DZC_fwd*(u(1) > 0) - DZC_rev*(u(1) < 0)';
try
    set_param(dzc, 'Expr', expr);
catch
    try
        set_param(dzc, 'Expression', expr);
    catch err
        warnings{end+1} = ['Dead-zone compensation: set the expression to ' expr ' (' err.message ')'];
    end
end

% ------------------------------------------------------------------ driver
blk('simulink/Discontinuities/Saturation', 'Driver saturation', [630 92 670 122], ...
    'UpperLimit', 'PWM_max', 'LowerLimit', '-PWM_max');
blk('simulink/Discontinuities/Quantizer', 'PWM resolution', [695 92 735 122], ...
    'QuantizationInterval', 'q_pwm');
blk('simulink/Discontinuities/Dead Zone', 'Driver dead zone', [765 92 805 122], ...
    'LowerValue', 'DZ_lo', 'UpperValue', 'DZ_hi');
blk('simulink/Math Operations/Gain', 'Driver gain Kdr', [835 92 875 122], 'Gain', 'Kdr');

% ------------------------------------------------------------------ motor (Phase 1 model)
blk('simulink/Math Operations/Sum', 'Armature sum', [905 97 925 117], ...
    'IconShape', 'round', 'Inputs', '|+-');
blk('simulink/Math Operations/Gain', 'Electrical part', [950 92 990 122], 'Gain', '1/R');
blk('simulink/Math Operations/Gain', 'Torque constant Kt', [1015 92 1055 122], 'Gain', 'K');
blk('simulink/Continuous/Transfer Fcn', 'Mechanical part', [1085 89 1165 125], ...
    'Numerator', '[1]', 'Denominator', '[J B]');
blk('simulink/Math Operations/Gain', 'Back-EMF Kb', [1015 160 1055 190], ...
    'Gain', 'K', 'Orientation', 'left');
blk('simulink/Math Operations/Gain', 'Gear ratio', [1200 92 1240 122], 'Gain', '1/N');
blk('simulink/Continuous/Integrator', 'Integrator', [1265 92 1305 122], ...
    'InitialCondition', 'theta0_deg*pi/180');
blk('simulink/Math Operations/Gain', 'rad to deg', [1330 92 1370 122], 'Gain', '180/pi');

% ------------------------------------------------------------------ sensor feedback
blk('simulink/Math Operations/Gain', 'Encoder Ks', [1240 230 1280 260], ...
    'Gain', 'Ks', 'Orientation', 'left');
blk('simulink/Discontinuities/Quantizer', 'Encoder counts', [1150 230 1190 260], ...
    'QuantizationInterval', 'q_cnt', 'Orientation', 'left');

% ------------------------------------------------------------------ logging / display
blk('simulink/Math Operations/Gain', 'Measured angle', [1060 290 1100 320], 'Gain', '1/Ks');
logs = {'log r', 'r_log', [130 20 210 50]; ...
        'log theta', 'theta_log', [1420 92 1500 122]; ...
        'log theta_meas', 'theta_meas_log', [1140 290 1220 320]; ...
        'log pwm', 'pwm_log', [765 20 845 50]};
for k = 1:size(logs, 1)
    blk('simulink/Sinks/To Workspace', logs{k, 1}, logs{k, 3}, ...
        'VariableName', logs{k, 2}, 'SaveFormat', 'Structure With Time', ...
        'SampleTime', 'Ts', 'MaxDataPoints', 'inf');
end
blk('simulink/Signal Routing/Mux', 'Mux', [1260 340 1265 380], 'Inputs', '2');
blk('simulink/Sinks/Scope', 'Scope r and theta', [1300 345 1330 375]);

% ------------------------------------------------------------------ wiring
ln('Setpoint r/1', 'Input transducer Ks/1');
ln('Setpoint r/1', 'log r/1');
ln('Input transducer Ks/1', 'Setpoint counts/1');
ln('Setpoint counts/1', 'Error sum/1');
ln('Error sum/1', 'Counts to degrees/1');
ln('Counts to degrees/1', 'PID Controller/1');
ln('PID Controller/1', 'Dead-zone compensation/1');
ln('Dead-zone compensation/1', 'Driver saturation/1');
ln('Driver saturation/1', 'PWM resolution/1');
ln('PWM resolution/1', 'Driver dead zone/1');
ln('PWM resolution/1', 'log pwm/1');
ln('Driver dead zone/1', 'Driver gain Kdr/1');
ln('Driver gain Kdr/1', 'Armature sum/1');
ln('Armature sum/1', 'Electrical part/1');
ln('Electrical part/1', 'Torque constant Kt/1');
ln('Torque constant Kt/1', 'Mechanical part/1');
ln('Mechanical part/1', 'Gear ratio/1');
ln('Mechanical part/1', 'Back-EMF Kb/1');
ln('Back-EMF Kb/1', 'Armature sum/2');
ln('Gear ratio/1', 'Integrator/1');
ln('Integrator/1', 'rad to deg/1');
ln('rad to deg/1', 'log theta/1');
ln('rad to deg/1', 'Encoder Ks/1');
ln('Encoder Ks/1', 'Encoder counts/1');
ln('Encoder counts/1', 'Error sum/2');
ln('Encoder counts/1', 'Measured angle/1');
ln('Measured angle/1', 'log theta_meas/1');
ln('Setpoint r/1', 'Mux/1');
ln('Measured angle/1', 'Mux/2');
ln('Mux/1', 'Scope r and theta/1');

% ------------------------------------------------------------------ settings
set_param(mdl, 'Solver', 'ode45', 'StopTime', 't_stop', 'MaxStep', '1e-3', ...
    'RelTol', '1e-6', 'PreLoadFcn', 'init_phase2;');
try
    set_param(mdl, 'ReturnWorkspaceOutputs', 'on');
catch
end
try
    note = add_block('built-in/Note', [mdl '/note'], 'Position', [20 400]);
    set_param(note, 'Text', sprintf(['Phase 2 closed loop - parameters from phase2_params.m (run init_phase2).\n' ...
        'Linear verification: DZ_lo = DZ_hi = 0, DZC = 0, PWM_max = Inf, q_cnt = q_pwm = 1e-9 (see cl_transfer_function.m).']));
catch
end

save_system(mdl, slx);
fprintf('Saved %s\n', slx);

% ------------------------------------------------------------------ smoke test + picture
try
    out = sim(mdl);
    th = out.get('theta_meas_log');
    fprintf('Smoke test OK: %d samples, final angle %.2f deg (set-point 30 deg)\n', ...
        numel(th.time), th.signals.values(end));
catch err
    warnings{end+1} = ['Smoke-test simulation failed: ' err.message];
end
try
    print(['-s' mdl], '-dpng', '-r200', fullfile(here, 'simulink_closed_loop.png'));
    fprintf('Diagram exported to simulink_closed_loop.png\n');
catch err
    warnings{end+1} = ['Diagram export failed: ' err.message];
end
if ~isempty(warnings)
    fprintf(2, '\nWARNINGS - please check these blocks by hand:\n');
    fprintf(2, '  - %s\n', warnings{:});
end

% ------------------------------------------------------------------ helpers (nested)
    % (variables of nested functions are shared with the parent if the names
    %  match, so the helper uses its own names: kk, errB)
    function h = blk(lib, name, pos, varargin)
        h = add_block(lib, [mdl '/' name], 'Position', pos);
        for kk = 1:2:numel(varargin)
            try
                set_param(h, varargin{kk}, varargin{kk+1});
            catch errB
                warnings{end+1} = sprintf('%s: could not set %s = %s (%s)', ...
                    name, varargin{kk}, varargin{kk+1}, errB.message);
            end
        end
    end
    function ln(src, dst)
        add_line(mdl, src, dst, 'autorouting', 'on');
    end
end
