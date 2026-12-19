function print_matrix(M, title_str, Mb, title_b)
%PRINT_MATRIX  Print a performance matrix (optionally two side by side).
if nargin < 3, Mb = []; end
fprintf('\n%s', title_str);
if ~isempty(Mb), fprintf('   ||   %s', title_b); end
fprintf('\n%-12s %8s %8s %8s %8s', 'step', 'OS [%]', 'ts [s]', 'tr [s]', 'ess[deg]');
if ~isempty(Mb), fprintf('   || %8s %8s %8s %8s', 'OS [%]', 'ts [s]', 'tr [s]', 'ess[deg]'); end
fprintf('\n');
for k = 1:numel(M)
    fprintf('%4g -> %-4g %8.1f %8.2f %8.3f %8.2f', M(k).from, M(k).to, M(k).os_pct, M(k).ts, M(k).tr, M(k).ess);
    if ~isempty(Mb)
        fprintf('   || %8.1f %8.2f %8.3f %8.2f', Mb(k).os_pct, Mb(k).ts, Mb(k).tr, Mb(k).ess);
    end
    fprintf('\n');
end
end
