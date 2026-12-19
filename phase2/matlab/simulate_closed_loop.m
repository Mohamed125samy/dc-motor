function res = simulate_closed_loop(P, ref_data, t_stop)
%SIMULATE_CLOSED_LOOP  Run dc_motor_closed_loop.slx with the parameters in P.
%   RES = SIMULATE_CLOSED_LOOP(P, REF_DATA, T_STOP)
%     P         struct from phase2_params (change any field before calling)
%     REF_DATA  [time, setpoint_deg] for the "Setpoint r" From Workspace block
%     T_STOP    end time [s]
%   RES.t      sample times (controller rate Ts, like the Arduino telemetry)
%   RES.r      set-point [deg]
%   RES.y      measured angle = encoder counts / Ks [deg]   (what the GUI shows)
%   RES.theta  true output-shaft angle [deg]
%   RES.pwm    PWM command sent to the driver
mdl = 'dc_motor_closed_loop';
if ~bdIsLoaded(mdl)
    if exist(mdl, 'file') ~= 4
        error('simulate_closed_loop:nomodel', ...
            'Model %s.slx not found - run build_closed_loop_model first.', mdl);
    end
    load_system(mdl);
end
in = Simulink.SimulationInput(mdl);
fn = fieldnames(P);
for k = 1:numel(fn)
    in = in.setVariable(fn{k}, P.(fn{k}));
end
in = in.setVariable('ref_data', ref_data);
in = in.setVariable('t_stop', t_stop);
in = in.setModelParameter('StopTime', num2str(t_stop, 12));
out = sim(in);
s = out.get('theta_meas_log'); res.t = s.time(:); res.y = s.signals.values(:);
s = out.get('theta_log');      res.theta = s.signals.values(:);
s = out.get('r_log');          res.r = s.signals.values(:);
s = out.get('pwm_log');        res.pwm = s.signals.values(:);
end
