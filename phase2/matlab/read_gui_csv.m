function D = read_gui_csv(file)
%READ_GUI_CSV  Read a CSV file exported by phase2/gui/motor_gui.html.
%   D = READ_GUI_CSV(FILE) returns
%     D.source   'hardware' or 'SIMULATED ...' (GUI demo mode)
%     D.gains    struct Kp, Ki, Kd, N, comp_fwd, comp_rev, Ts_ms, CPR (when present)
%     D.hold, D.band_pct   (matrix files)
%     D.cols     column names (cell array)
%     D.data     numeric matrix, one row per sample
%     D.col      struct of column indices, e.g. D.data(:, D.col.angle_deg)
%   Works for "Export matrix data", "Export trials" and "Export raw log".
fid = fopen(file, 'r');
if fid < 0, error('read_gui_csv:open', 'Cannot open %s', file); end
c = onCleanup(@() fclose(fid));
D.source = ''; D.gains = struct(); D.hold = NaN; D.band_pct = NaN;
D.cols = {}; rows = {};
while true
    ln = fgetl(fid);
    if ~ischar(ln), break; end
    ln = strtrim(ln);
    if isempty(ln), continue; end
    if ln(1) == '#'
        body = strtrim(ln(2:end));
        if strncmp(body, 'source:', 7)
            D.source = strtrim(body(8:end));
        elseif strncmp(body, 'gains:', 6)
            toks = regexp(body(7:end), '(\w+)=x?([-+0-9.eE]+)', 'tokens');
            for k = 1:numel(toks), D.gains.(toks{k}{1}) = str2double(toks{k}{2}); end
        elseif strncmp(body, 'hold_s=', 7)
            v = sscanf(body, 'hold_s=%f band_pct=%f');
            if numel(v) == 2, D.hold = v(1); D.band_pct = v(2); end
        end
        continue
    end
    if isempty(D.cols)
        D.cols = strsplit(ln, ',');
        continue
    end
    rows{end+1} = ln; %#ok<AGROW>
end
n = numel(rows); m = numel(D.cols);
D.data = nan(n, m);
for k = 1:n
    v = str2double(strsplit(rows{k}, ','));
    D.data(k, 1:min(m, numel(v))) = v(1:min(m, numel(v)));
end
D.col = struct();
for k = 1:m, D.col.(matlab.lang.makeValidName(D.cols{k})) = k; end
end
