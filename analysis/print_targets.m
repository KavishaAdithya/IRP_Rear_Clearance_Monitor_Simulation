function print_targets(Rm, p)
% print_targets  O7 helper: CA2 §7.6 / Guide §6 targets per fault type for
%   the main set, by the rule of three (shown only with zero failures):
%   detection >= 95 % (a failure = not detected), isolation >= 90 % (a
%   failure = detected but not exactly the faulty sensors excluded),
%   indication <= 300 ms (a failure = detected, degraded not shown within
%   300 ms and not masked by the rear stop), never clear while degraded,
%   no contact.
types = p.flt.fault_types;  lim = p.lat.fault_max;
fprintf('\n   Targets per type (rule of three; SHOWN only with zero failures)\n');
fprintf('   %-13s %4s %-24s %-24s %-24s %6s %6s\n', 'type', 'n', 'detection >= 95 %', 'isolation >= 90 %', 'indication <= 300 ms', 'clear', 'cont');
for g = 1:numel(types)
    R = Rm([Rm.group] == g);  if isempty(R), continue; end
    n = numel(R);  det = [R.detected] == 1;
    fd = sum(~det);
    fi = sum(det & ~([R.isolated] == 1));
    ind_ok = [R.indicated] == 1 & [R.t_indicate] <= lim + 1e-9;
    fn = sum(det & ~ind_ok & ~([R.masked] == 1));
    rd = rule_of_three(n, fd, 1 - p.flt.detect_target);
    ri = rule_of_three(n, fi, 1 - p.flt.isolate_target);
    rn = rule_of_three(n, fn, 1 - p.flt.detect_target);
    fprintf('   %-13s %4d %-24s %-24s %-24s %6d %6d\n', types{g}, n, ...
            sprintf('%d fail, %s', fd, ifelse_str(rd.pass, 'SHOWN', 'not shown')), ...
            sprintf('%d fail, %s', fi, ifelse_str(ri.pass, 'SHOWN', 'not shown')), ...
            sprintf('%d fail, %s', fn, ifelse_str(rn.pass, 'SHOWN', 'not shown')), ...
            sum([R.clear_after_deg]), sum([R.contact]));
end
end
