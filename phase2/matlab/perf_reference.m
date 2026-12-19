function [ref_data, t_steps, steps] = perf_reference(Ts, t_hold, t_first, steps)
%PERF_REFERENCE  Stair set-point for the performance-matrix test.
%   [REF_DATA, T_STEPS, STEPS] = PERF_REFERENCE(TS, T_HOLD, T_FIRST) returns
%   REF_DATA = [time, setpoint_deg] for the "From Workspace" block (no
%   interpolation): 0 -> 45 -> 90 -> 180 -> 30 deg, the first step at T_FIRST,
%   then one step every T_HOLD seconds.  T_STEPS are the controller sample
%   instants at which each new set-point is applied; STEPS is the [from to] list.
%   The break points are placed Ts/2 before the sample instants so that the
%   discrete reference changes exactly at T_STEPS (no floating-point ambiguity).
if nargin < 2 || isempty(t_hold),  t_hold  = 3;   end
if nargin < 3 || isempty(t_first), t_first = 0.1; end
if nargin < 4 || isempty(steps),   steps = [0 45; 45 90; 90 180; 180 30]; end
n = size(steps, 1);
t_steps = t_first + (0:n-1)'*t_hold;
t_steps = round(t_steps/Ts)*Ts;                 % on the controller grid
ref_data = [0, steps(1,1); t_steps - Ts/2, steps(:,2)];
end
