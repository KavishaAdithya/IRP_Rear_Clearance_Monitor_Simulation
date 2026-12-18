function s = s9e_row(group, item, n, ok, r)
% s9e_row  Step 9e helper: one row of results/S9e_summary.csv.
%   group, item: labels; n runs scored; ok runs that met the target;
%   r: rule_of_three result for the failures (n - ok).
v = 'NOT shown';  if r.pass, v = 'SHOWN'; end
s = struct('group', group, 'item', item, 'n', n, 'ok', ok, 'fail', n - ok, ...
           'pct', 100 * ok / max(n, 1), 'bound95', 100 * r.upper95, 'verdict', v);
end
