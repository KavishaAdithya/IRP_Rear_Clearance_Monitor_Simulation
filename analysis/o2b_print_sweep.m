function o2b_print_sweep(title_str, RR, thrs, n, p)
% o2b_print_sweep  Print one O2b sweep table (step 7b): one line per rear
%   caution threshold. RR{t} = rows from run_batch at thrs(t); n runs each.
%   Columns: contacts and the exact 95 % upper bound on the contact rate
%   (rule_of_three); runs that did not reach crawl before the 1.0 m line
%   (room < 0); room when crawl was reached (smallest, 5th percentile,
%   median); smallest and median final rear gap; scorer totals (false,
%   missed, grey episodes, latency failures; Guide §6) and the largest
%   measured latency (D18).
fprintf('\n%s, %d runs per threshold, 4 km/h rear-led (D19), realistic sensors\n', title_str, n);
fprintf('   %-7s %5s %8s %6s %8s %8s %8s %8s %8s %5s %5s %5s %5s %7s\n', 'caution', 'cont', 'bound%', ...
        'late', 'room min', 'room p5', 'room p50', 'rear min', 'fin p50', 'false', 'miss', 'grey', 'latF', 'lat ms');
for t = 1:numel(RR)
    R = RR{t};  c = sum([R.contact]);
    r3 = rule_of_three(numel(R), c, p.req.R5_false_rate);
    room = [R.room];
    fprintf('   %-7.2f %5d %8.2f %6d %8.3f %8.3f %8.3f %8.3f %8.3f %5d %5d %5d %5d %7.0f\n', thrs(t), c, ...
            100 * r3.upper95, sum(~(room >= 0)), min(room), pct(room, 5), pct(room, 50), min([R.min_rear]), ...
            pct([R.final_rear], 50), sum([R.false]), sum([R.missed]), sum([R.grey]), sum([R.lat_fail]), ...
            1000 * max([R.max_lat_meas]));
end
fprintf('   late = crawl not reached before the 1.0 m stop line (room < 0 or never). bound%% = exact 95 %% upper bound.\n');
end
