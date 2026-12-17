function print_group(Rg, name, lim)
% print_group  O7 helper: one table line for a group of fault runs (A67).
n = numel(Rg);  det = [Rg.detected] == 1;  ti = [Rg.t_indicate];
ok_ind = [Rg.indicated] == 1 & ti <= lim + 1e-9;
tif = ti(isfinite(ti) & [Rg.indicated] == 1);
tstr = '      -';
if ~isempty(tif), tstr = sprintf('%5.0f/%5.0f', 1000 * median(tif), 1000 * max(tif)); end
fprintf('   %-13s %4d %9d %9d %6d %6d %9d %7d %13s %5d %5d %6d %6d\n', name, n, sum(det), ...
        sum([Rg.isolated]), sum([Rg.unisol]), sum([Rg.wrong_excl] > 0), sum(ok_ind), sum([Rg.masked]), ...
        tstr, sum([Rg.clear_after_deg]), sum([Rg.contact]), sum([Rg.missed] > 0), sum([Rg.onset_unseen]));
end
