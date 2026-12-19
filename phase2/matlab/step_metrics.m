function m = step_metrics(t, y, th0, th1, t_step, band_pct, min_band, tail)
%STEP_METRICS  Step-response metrics (same definitions as the GUI and dcmotor.py).
%   M = STEP_METRICS(T, Y, TH0, TH1, T_STEP, BAND_PCT, MIN_BAND, TAIL)
%   for a step of the set-point from TH0 to TH1 [deg] applied at T_STEP [s]:
%     M.os_pct  percent overshoot  = max overshoot beyond TH1 (direction of motion) / |TH1-TH0| * 100
%     M.ts      settling time [s]   = last time |Y-TH1| > band, measured from T_STEP
%               band = max(BAND_PCT % of |TH1-TH0|, MIN_BAND)  (MIN_BAND = 1 encoder count)
%               NaN if the response is still outside the band at the end of the window
%     M.tr      10-90 % rise time [s]
%     M.tp      peak time [s] (NaN when there is no overshoot)
%     M.ess     steady-state error TH1 - mean(Y over the last TAIL s) [deg]
%     M.peak    value of Y at the peak [deg]
if nargin < 6 || isempty(band_pct), band_pct = 2;   end
if nargin < 7 || isempty(min_band), min_band = 0;   end
if nargin < 8 || isempty(tail),     tail     = 0.3; end
t = t(:); y = y(:);
sel = t >= t_step - 1e-9;
tt = t(sel) - t_step;
yy = y(sel);
d = th1 - th0;
sg = sign(d); if sg == 0, sg = 1; end
mag = abs(d);
prog = sg*(yy - th0);                 % progress toward the target
over = sg*(yy - th1);                 % > 0 beyond the target
[omax, kp] = max(over);
if mag > 0, m.os_pct = max(0, omax)/mag*100; else, m.os_pct = 0; end
if m.os_pct > 0, m.tp = tt(kp); else, m.tp = NaN; end
m.band = max(band_pct/100*mag, min_band);
outside = abs(yy - th1) > m.band + 1e-9;
if any(outside)
    klast = find(outside, 1, 'last');
    if klast == numel(tt), m.ts = NaN; else, m.ts = tt(klast + 1); end
else
    m.ts = 0;
end
k10 = find(prog >= 0.1*mag - 1e-9, 1);
k90 = find(prog >= 0.9*mag - 1e-9, 1);
if isempty(k10) || isempty(k90), m.tr = NaN; else, m.tr = tt(k90) - tt(k10); end
if numel(tt) > 1, dt = tt(2) - tt(1); else, dt = 0.01; end
ntail = max(1, round(tail/dt));
m.ess = th1 - mean(yy(max(1, end - ntail + 1):end));
m.peak = yy(kp);
end
