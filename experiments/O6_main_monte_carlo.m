% O6_main_monte_carlo  Step 8 (O6): 600 fault-free docking runs.
%   R5 (false warnings < 2 %) and R8 (missed warnings < 0.5 %) by the rule
%   of three: shown only with ZERO false and ZERO missed in 600 runs (CA2
%   §6.10, Guide §9 decisions 2-3). Also reported (Guide §8 step 8): grey
%   zone, contact, chatter; plus latency (R1/R2, D18), dock outcome (CA2
%   §6.2, D9, D14, D16) and reading errors (R3). False faults need the fault
%   layers (step 9), which re-runs these same 600 seeds.
%   Normal bay geometry, D16 'correct' rule, rear caution 4.0 m (user,
%   2026-12-17), realistic sensors, closed loop. Each run draws: container,
%   yaw / articulation (A47), start gap (A38), approach speed 1-4 km/h
%   (A45), driver (A39), sensor realisation (A13-A18), LiDAR phase. Crawl
%   speed at the 1 km/h limit (A46). See analysis/o6_draw.
%   Scoring is fixed before running (Guide §6, score_run, D18): grey zone
%   (+-15 cm) = pass but counted; strict counts also reported; contact
%   always fails; latency <= 0.5 s from the measured crossing. RESULTS are
%   printed, not turned into PASS/FAIL: a false or missed warning is a
%   finding, not a broken script. Only code checks can fail.
%   Parts:
%     A  draw checks: ranges, means, container share, start gap inside its
%        range, same seed = same draws
%     B  builder check: o6_one_run with the S5d part B inputs (error-free
%        sensors, CA2 driver, 4 km/h, start 1.2 m) = s5d_run exactly, and the
%        S5d numbers (docked lateral 0.458 / 0.408 m, final rear 0.415 m)
%     C  the batch: all runs done, no timeout, no degraded lamp (no fault
%        logic yet: any degraded would be a bug), lamp dark only at start-up
%     D  results tables;  E  figures and CSV
%   Quick test (20 runs, about 7 min in Octave):
%       o6_quick = true;  O6_main_monte_carlo
%   Full run (default): 600 runs, about 3 h in Octave (about 18 s per run).
%   Checkpoint every 10 runs in results/O6_ckpt/: run the script again to
%   carry on after a stop; delete that folder after any parameter change.
%   Output: printed tables, results/O6_runs.csv, O6_summary.png,
%   O6_closest_run.png, O6_fail_run_<i>.png for failing runs (quick: *_quick).

clc;
if ~exist('o6_quick', 'var') || isempty(o6_quick), o6_quick = false; end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;   % realistic models
LP = p.lamp;
if o6_quick, n = p.o6.quick_n; sfx = '_quick'; mode_str = 'QUICK TEST';
else,        n = p.o6.n;       sfx = '';       mode_str = 'FULL'; end
res_dir = fullfile(root, 'results');
ck_dir = fullfile(res_dir, ['O6_ckpt' sfx]);
if ~exist(ck_dir, 'dir'), mkdir(ck_dir); end
rows = {};
yes = @(c) double(logical(c));
fprintf('O6 main Monte Carlo: %s mode, %d runs, rear caution %.1f m\n', mode_str, n, p.thr.rear_caution);

%% A. Draw checks
nA = 5000;
D = zeros(nA, 7);  inr = true;
for i = 1:nA
    dr = o6_draw(p1, 100000 + i);                     % indices outside the batch
    [lo, hi] = start_y0_range(p1, struct('x0', p.veh.farthest_corner_x, 'psi', dr.psi, 'gamma', dr.gamma));
    inr = inr && dr.y0 >= lo - 1e-12 && dr.y0 <= hi + 1e-12;
    D(i, :) = [rad2deg(dr.psi), rad2deg(dr.gamma), 3.6 * dr.v0, dr.L == p.veh.container_len_40ft, dr.phase, dr.y0, dr.drv.reaction];
end
inside = @(x, r) all(x >= r(1) - 1e-12 & x <= r(2) + 1e-12);
rows(end+1, :) = {'A  yaw inside 0-3 deg (5000 draws)', 1, yes(inside(D(:, 1), p.o6.yaw_deg)), 0};
rows(end+1, :) = {'A  articulation inside 0-10 deg', 1, yes(inside(D(:, 2), p.o6.gamma_deg)), 0};
rows(end+1, :) = {'A  approach speed inside 1-4 km/h', 1, yes(inside(D(:, 3), p.o6.speed_kmh)), 0};
rows(end+1, :) = {'A  start gap inside start_y0_range (A38)', 1, yes(inr), 0};
rows(end+1, :) = {'A  LiDAR phase inside 0-9 steps', 1, yes(inside(D(:, 5), [0, p.sim.lid_every - 1])), 0};
rows(end+1, :) = {'A  mean approach speed [km/h]', mean(p.o6.speed_kmh), mean(D(:, 3)), 0.05};
rows(end+1, :) = {'A  mean yaw [deg]', mean(p.o6.yaw_deg), mean(D(:, 1)), 0.05};
rows(end+1, :) = {'A  mean articulation [deg]', mean(p.o6.gamma_deg), mean(D(:, 2)), 0.15};
rows(end+1, :) = {'A  share of 40 ft containers', 0.5, mean(D(:, 4)), 0.03};
rows(end+1, :) = {'A  mean driver reaction [s]', p.drv.reaction_time, mean(D(:, 7)), 0.01};
da = o6_draw(p1, 7);  na = rand;  db = o6_draw(p1, 7);  nb = rand;
rows(end+1, :) = {'A  same seed: same draws and noise stream', 1, ...
                  yes(isequal(rmfield(da, 'pd'), rmfield(db, 'pd')) && na == nb), 0};

%% B. Builder check against S5d part B
sr0 = sensor_realisation(p1, 'nominal');
caseB = {'typical 20 ft 1.5/5', deg2rad(1.5), deg2rad(5), p.veh.container_len_20ft, 0.458;
         'worst 40 ft 3/10',    p.veh.yaw_max, p.veh.articulation_max, p.veh.container_len_40ft, 0.408};
for c = 1:2
    drB = struct('seed', NaN, 'pd', p1, 'drv', struct('reaction', p.drv.reaction_time, ...
                 'brake_lag', p.drv.brake_lag, 'decel', p.drv.decel), 'L', caseB{c, 4}, ...
                 'psi', caseB{c, 2}, 'gamma', caseB{c, 3}, 'v0', p.drv.approach_speed, 'y0', 1.2, ...
                 'phase', 0, 'sr', sr0);
    rB = o6_one_run(p1, 0, drB);
    oS = simulate_run(p1, setfield(s5d_run(p1, caseB{c, 2}, caseB{c, 3}, caseB{c, 4}, 0, 1.2), 'sr', sr0)); %#ok<SFLD>
    tag = sprintf('B  %s:', caseB{c, 1});
    rows(end+1, :) = {[tag ' = s5d_run (final rear, lat diff)'], 0, ...
                      abs(rB.final_rear - oS.log.rear_gap(end)) + abs(rB.final_lat - oS.log.lat_gap(end)), 0}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' docked lateral (S5d) [m]'], caseB{c, 5}, rB.final_lat, 0.0015}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' final rear (S5d) [m]'], 0.415, rB.final_rear, 0.0015}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' no contact, no failure'], 0, rB.contact + rB.fail, 0}; %#ok<AGROW>
end

%% C. The batch
tic;
R = run_batch(@(i) o6_one_run(p1, i), n, ...
              struct('file', fullfile(ck_dir, 'o6_runs.mat'), 'label', 'O6'));
tC = toc;
rsn = {R.reason};
rows(end+1, :) = {'C  all runs done', n, numel(R), 0};
rows(end+1, :) = {'C  no run hit the time guard (A7)', 0, sum(strcmp(rsn, 'timeout')), 0};
rows(end+1, :) = {'C  no degraded lamp (no fault logic yet)', 0, sum([R.degraded]), 0};
rows(end+1, :) = {'C  lamp dark only at start-up (A33)', 0, sum([R.dark_late]), 0};
rows(end+1, :) = {'C  same seed index as planned', 1, yes(isequal([R.seed], p.runs.seed_base + p.o6.seed_offset + (1:n))), 0};

%% Print checks
fprintf('\nStep 8 O6 main Monte Carlo   (%s)   %s mode\n', p.version, mode_str);
fprintf('%-56s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 96));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};
    pass = abs(dv) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-56s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 96));

%% D. Results
cnt = @(f) sum([R.(f)]);
runs_with = @(f) sum([R.(f)] > 0);
r5 = rule_of_three(n, runs_with('false'), p.req.R5_false_rate);
r8 = rule_of_three(n, runs_with('missed'), p.req.R8_missed_rate);
r5s = rule_of_three(n, runs_with('false_strict'), p.req.R5_false_rate);
r8s = rule_of_three(n, runs_with('missed_strict'), p.req.R8_missed_rate);
fprintf('\nD1  R5 and R8 (manoeuvres with at least one failure; a run counts once)\n');
fprintf('   %-34s %6s %8s %10s  %s\n', '', 'runs', 'rate %', 'bound95 %', 'verdict');
vtxt = {'NOT shown', 'SHOWN'};  vd = @(r) vtxt{1 + r.pass};
fprintf('   %-34s %6d %8.2f %10.2f  %s (target < %.1f %%)\n', 'R5 false (grey zone = pass)', r5.f, 100 * r5.f / n, 100 * r5.upper95, vd(r5), 100 * p.req.R5_false_rate);
fprintf('   %-34s %6d %8.2f %10.2f  %s (target < %.1f %%)\n', 'R8 missed (grey zone = pass)', r8.f, 100 * r8.f / n, 100 * r8.upper95, vd(r8), 100 * p.req.R8_missed_rate);
fprintf('   %-34s %6d %8.2f %10.2f  %s\n', 'R5 false, strict', r5s.f, 100 * r5s.f / n, 100 * r5s.upper95, vd(r5s));
fprintf('   %-34s %6d %8.2f %10.2f  %s\n', 'R8 missed, strict', r8s.f, 100 * r8s.f / n, 100 * r8s.upper95, vd(r8s));
fprintf('   Rule of three needs %d runs for R5 and %d for R8, with zero failures (CA2 §6.10).\n', r5.n_needed, r8.n_needed);
fprintf('   False episodes %d, missed episodes %d (rule); grey-zone episodes %d in %d runs.\n', ...
        cnt('false_events'), cnt('missed_events'), cnt('grey'), runs_with('grey'));
fprintf('   Contact: %d runs.   Any failure (contact, false, missed, latency): %d runs.\n', cnt('contact'), cnt('fail'));
if cnt('fail') > 0, fprintf('   Failing runs: %s\n', mat2str([R([R.fail] > 0).i])); end

fprintf('\nD2  Latency (R1, R2: <= %.1f s from the MEASURED crossing, D18; O3)\n', p.lat.warning_max);
names = {'lat caution', 'rear caution', 'lat stop', 'rear stop'};
fl = {'lm_lat_caution', 'lm_rear_caution', 'lm_lat_stop', 'lm_rear_stop'};
for j = 1:4
    x = [R.(fl{j})];  fin = x(isfinite(x));
    fprintf('   %-13s timed in %3d runs: max %4.0f ms, median %4.0f ms, over 0.5 s %d, never lit %d\n', names{j}, ...
            numel(fin), 1000 * max([0, fin]), 1000 * pct(fin, 50), sum(fin > p.lat.warning_max + 1e-9), sum(isinf(x)));
end
fprintf('   From the TRUE crossing (reported): max %.0f ms.  Largest overshoot past a line: %.1f cm (R3 15 cm).\n', ...
        1000 * max([R.max_lat_true]), 100 * max([R.max_overshoot]));

fprintf('\nD3  Lamp chatter (lamp back to a state it left < 1 s before; 5 cm hysteresis, CA2 §6.9)\n');
ch = [R.chatter];  f0 = [R.f0];
fprintf('   %d chatter events in %d runs.', sum(ch), sum(ch > 0));
if any(ch > 0)
    fprintf('  Drift factor f of those runs: %.3f-%.3f (all runs %.3f-%.3f).', min(f0(ch > 0)), max(f0(ch > 0)), min(f0), max(f0));
end
fprintf('\n');

fprintf('\nD4  Dock outcome\n');
fr = [R.final_rear];  fla = [R.final_lat];
fprintf('   final rear gap: min %.3f, median %.3f, max %.3f m; CA2 §6.2 band 0.20-0.50 m: below %d runs, above %d runs\n', ...
        min(fr), pct(fr, 50), max(fr), sum(fr < 0.20), sum(fr > 0.50));
lsr = [R.ls_rear];
late_ls = sum(fr > 0.50 & lsr < p.thr.rear_stop + 1.0);
fprintf('   (above the band = stopped short of the dock. %d of them got the lateral stop (D16) with the rear within\n', late_ls);
fprintf('    1 m of the rear stop line, so the truck came to rest inside the rear stop zone and the rear stop ended\n');
fprintf('    the run; the rest stopped early because of a quick drawn driver, A39)\n');
fprintf('   docked lateral gap: min %.3f, median %.3f, max %.3f m; smallest lateral gap in a run: %.3f m\n', ...
        min(fla), pct(fla, 50), max(fla), min([R.min_lat]));
fprintf('   overhang max %.3f m (D9 limit %.2f); off-target docks %d; lateral-stop corrections (D16) %d runs;\n', ...
        max([R.overhang]), p.dock.overhang_max, cnt('off_target'), cnt('n_corr'));
fprintf('   started inside lateral caution and crawled the whole way (D14): %d runs; run length median %.0f s\n', ...
        cnt('crawl_all'), pct([R.sim_s], 50));

fprintf('\nD5  Reading errors in motion (R3: +-%.0f cm), largest per run\n', 100 * p.req.R3_tol);
fprintf('   LiDAR rear gap: max %.1f cm   LiDAR corner gap: max %.1f cm   ranger filtered: max %.1f cm\n', ...
        100 * max([R.err_rear]), 100 * max([R.err_corner]), 100 * max([R.err_rng]));
fprintf('   estimates over 15 cm: %d of %d (in %d runs)\n', cnt('err_n_over'), cnt('err_n'), runs_with('err_n_over'));
fprintf('   Ranger errors are against the container near side, 10 cm from each end skipped (A48).\n');

fprintf('\nD6  False faults: not available until step 9 (no fault layers yet). Step 9 re-runs these %d seeds.\n', n);
fprintf('\nD7  Draws: approach %.2f-%.2f km/h, yaw %.2f-%.2f deg, articulation %.2f-%.2f deg, f %.3f-%.3f,\n', ...
        min([R.v0_kmh]), max([R.v0_kmh]), min([R.psi_deg]), max([R.psi_deg]), min([R.gamma_deg]), max([R.gamma_deg]), min(f0), max(f0));
fprintf('   start gap %.3f-%.3f m, 40 ft share %.2f, reaction %.2f-%.2f s, decel %.2f-%.2f m/s^2\n', ...
        min([R.y0]), max([R.y0]), mean([R.L] == p.veh.container_len_40ft), min([R.reaction]), max([R.reaction]), ...
        min([R.decel]), max([R.decel]));
fprintf('Batch time %.0f s (%.1f s per run)\n', tC, mean([R.cpu_s]));

%% E. CSV and figures
f_csv = fullfile(res_dir, ['O6_runs' sfx '.csv']);
write_rows_csv(R, f_csv);
fprintf('Saved %s\n', f_csv);
fig = figure('Visible', 'off', 'Position', [100 100 1200 800]);
subplot(2, 3, 1);
[hc, hx] = hist(fr, 20);  bar(hx, hc, 1);  hold on;  yl = ylim;
plot([0.20 0.20], yl, 'r--', [0.50 0.50], yl, 'r--');  hold off;
xlim([0, max(1, 1.05 * max(fr))]);
grid on;  box on;  xlabel('final rear gap (m)');  ylabel('runs');  title('final rear gap (CA2 §6.2 band)');
subplot(2, 3, 2);
[hc, hx] = hist(fla, 20);  bar(hx, hc, 1);  grid on;  box on;
xlabel('docked lateral gap (m)');  ylabel('runs');  title('docked lateral gap (D16 outcome)');
subplot(2, 3, 3);
lm = [R.max_lat_meas];
[hc, hx] = hist(1000 * lm, 20);  bar(hx, hc, 1);  hold on;  yl = ylim;
plot(1000 * p.lat.warning_max * [1 1], yl, 'r--');  hold off;
grid on;  box on;  xlabel('largest measured latency in run (ms)');  ylabel('runs');  title('R1/R2 latency (limit 500 ms)');
subplot(2, 3, 4);
ok = [R.fail] == 0 & [R.grey] == 0 & ch == 0;
gz = [R.fail] == 0 & [R.grey] > 0 & ch == 0;
cz = [R.fail] == 0 & ch > 0;  fz = [R.fail] > 0;
y0s = [R.y0];
pad = @(v, m) [v(m), NaN];                       % NaN keeps one line per group, even if empty
plot(pad(f0, ok), pad(y0s, ok), 'o', pad(f0, gz), pad(y0s, gz), 's', pad(f0, cz), pad(y0s, cz), 'd', ...
     pad(f0, fz), pad(y0s, fz), 'rx', 'LineWidth', 1.2);
grid on;  box on;  xlabel('drift factor f');  ylabel('start lateral gap y0 (m)');
legend({'clean', 'grey zone only', 'chatter', 'FAIL'}, 'Location', 'northwest');  title('runs by outcome');
subplot(2, 3, 5);
E = 100 * [[R.err_rear]', [R.err_corner]', [R.err_rng]'];
bins = 0.5:1:15.5;  hc = hist(E, bins);  bar(bins, hc, 1);  hold on;  yl = ylim;
plot(100 * p.req.R3_tol * [1 1], yl, 'r--');  hold off;
grid on;  box on;  xlabel('largest |error| in run (cm)');  ylabel('runs');
legend({'LiDAR rear', 'LiDAR corner', 'ranger', 'R3 15 cm'}, 'Location', 'northeast');  title('reading errors in motion (R3)');
subplot(2, 3, 6);
plot([R.v0_kmh], fr, 'o');  grid on;  box on;  xlabel('approach speed (km/h)');  ylabel('final rear gap (m)');
title('final rear gap against approach speed');
f_fig = fullfile(res_dir, ['O6_summary' sfx '.png']);
print(fig, f_fig, '-dpng', '-r150');  close(fig);
fprintf('Saved %s\n', f_fig);
% Closest call: smallest gap (rear or lateral) at any time in any run.
[~, kc] = min(min([R.min_rear; R.min_lat]));
[rk, ok_out] = o6_one_run(p1, R(kc).i);
f_run = fullfile(res_dir, ['O6_closest_run' sfx '.png']);
fig = plot_run(ok_out, p1, f_run);  close(fig);
fprintf('Closest call: run %d, smallest rear %.3f m, smallest lateral %.3f m. Saved %s\n', ...
        R(kc).i, rk.min_rear, rk.min_lat, f_run);
fi = [R([R.fail] > 0).i];
for k = 1:min(3, numel(fi))
    [~, of] = o6_one_run(p1, fi(k));
    f_f = fullfile(res_dir, sprintf('O6_fail_run_%d%s.png', fi(k), sfx));
    fig = plot_run(of, p1, f_f);  close(fig);
    fprintf('Failing run %d plotted: %s\n', fi(k), f_f);
end
fprintf('By eye (MATLAB): [~, out] = o6_one_run(p1, %d); animate_run(out, p1)\n', R(kc).i);

clear o6_quick                                 % next run is a full run unless set again
if n_fail > 0
    error('Step 8 check: %d code check(s) FAILED.', n_fail);
end
fprintf('All %d code checks PASSED (results above are reported, not judged by the script).\n', size(rows, 1));
