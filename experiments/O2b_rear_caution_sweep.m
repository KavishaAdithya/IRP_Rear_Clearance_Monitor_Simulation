% O2b_rear_caution_sweep  Step 7b (O2): rear caution sweep 4.0-5.5 m with a
%   random driver (Guide §9 decision 5; CA2 §6.3 and Table 19).
%   Rear-led straight truck (D19, A41) at 4 km/h, realistic sensors, closed
%   loop. Each run draws the driver (reaction, brake lag, deceleration: A39),
%   container length, LiDAR timing phase and sensor realisation. Run i uses
%   the same draws and noise stream at every threshold (A43).
%   Rule (fixed before running, Guide §6): the smallest zero-contact rear
%   caution is the smallest swept value with zero contacts there AND at
%   every larger value, in the main sweep. Parts C and E are reported
%   beside it and never replace it.
%   Parts:
%     A  unit checks: draw_driver limits, mean, spread; same seed = same
%        draws; factor 2 doubles each deviation; set_rear_caution
%     B  hand check: drawn drivers, error-free sensors: room at crawl and
%        final rear gap = hand numbers from the logged lamp
%     C  worst corner of the draws (A44: 1.8 s, 0.9 s, 3.5 m/s^2), one run
%        per threshold, error-free sensors: room = hand; contact reported
%     D  main sweep: 7 thresholds x p.o2.n_per_thr runs
%     E  sensitivity (Guide §3): every driver sigma x 2, p.o2.sens_thr
%   Quick test (10 runs per threshold, about 12 min in Octave):
%       o2b_quick = true;  O2b_rear_caution_sweep
%   Full run (default): 1,050 + 600 runs, about 3 h in Octave. Each
%   threshold saves a checkpoint in results/O2b_ckpt/; if the run is
%   stopped, run the script again and it carries on. Delete that folder to
%   start again (e.g. after a parameter change).
%   Helpers: model/draw_driver, model/set_rear_caution; analysis/o2b_draw,
%   o2b_one_run, o2b_print_sweep, o2b_thr_str, run_batch, o2_run, o2_margins,
%   pct, rule_of_three, plot_run.
%   Output: printed tables, results/O2b_sweep.csv, results/O2b_sweep.png,
%   results/O2b_closest_run.png (quick mode: *_quick). Error if a check fails.

clc;
if ~exist('o2b_quick', 'var') || isempty(o2b_quick), o2b_quick = false; end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;   % realistic models
sr0 = sensor_realisation(p1, 'nominal');
dt = p.sim.dt;  v = p.drv.approach_speed;  v_c = p.drv.crawl_speed;  sp = p.drv.spread;
thrs = p.thr.rear_caution_sweep;  nT = numel(thrs);
if o2b_quick
    n = p.o2.quick_n;  sfx = '_quick';
else
    n = p.o2.n_per_thr;  sfx = '';
end
res_dir = fullfile(root, 'results');
ck_dir = fullfile(res_dir, ['O2b_ckpt' sfx]);
if ~exist(ck_dir, 'dir'), mkdir(ck_dir); end
rows = {};
yes = @(c) double(logical(c));
% Distance from the step braking starts (at a) to the first logged row at
% or below v_end, incl. the part of that last 10 ms step at v_end.
tail = @(v0, v_end, a) (v0^2 - v_end^2) / (2 * a) + v_end * mod(dt - mod((v0 - v_end) / a, dt), dt);
mode_str = 'FULL';  if o2b_quick, mode_str = 'QUICK TEST'; end
fprintf('O2b rear caution sweep: %s mode, %d runs per threshold\n', mode_str, n);

%% A. Unit checks
rng(p.runs.seed_base + 6999, 'twister');
nA = 20000;  Z = zeros(nA, 3);  X = zeros(nA, 3);
for k = 1:nA
    [~, d] = draw_driver(p, 1);
    Z(k, :) = d.z;  X(k, :) = [d.reaction, d.brake_lag, d.decel];
end
mu = [p.drv.reaction_time, p.drv.brake_lag, p.drv.decel];
sg = [sp.reaction, sp.brake_lag, sp.decel];
tr = sp.trunc;
sd_cut = sqrt(1 - 2 * tr * exp(-tr^2 / 2) / sqrt(2 * pi) / erf(tr / sqrt(2)));   % sd of N(0,1) cut at +-3: 0.9866
out3 = abs(X - repmat(mu, nA, 1)) > tr * repmat(sg, nA, 1) + 1e-12;
rows(end+1, :) = {'A  draws outside +-3 sd (20000 x 3)', 0, sum(out3(:)), 0};
rows(end+1, :) = {'A  largest |mean z| of the 3 values', 0, max(abs(mean(Z))), 0.03};
rows(end+1, :) = {'A  smallest sd of z / cut-normal sd', 1, min(std(Z)) / sd_cut, 0.02};
rows(end+1, :) = {'A  largest sd of z / cut-normal sd', 1, max(std(Z)) / sd_cut, 0.02};
d1 = o2b_draw(p1, 5, 1);  n1 = randn;
d1b = o2b_draw(p1, 5, 1); n1b = randn;
rows(end+1, :) = {'A  same seed: same draws and noise stream', 1, ...
                  yes(isequal(d1.drv, d1b.drv) && d1.L == d1b.L && d1.phase == d1b.phase && isequal(d1.sr, d1b.sr) && n1 == n1b), 0};
d2 = o2b_draw(p1, 5, 2);  n2 = randn;
dev1 = [d1.drv.reaction, d1.drv.brake_lag, d1.drv.decel] - mu;
dev2 = [d2.drv.reaction, d2.drv.brake_lag, d2.drv.decel] - mu;
rows(end+1, :) = {'A  factor 2: each deviation doubled (max err)', 0, max(abs(dev2 - 2 * dev1)), 1e-12};
rows(end+1, :) = {'A  factor 2: same L, phase, sensors, noise', 1, ...
                  yes(d1.L == d2.L && d1.phase == d2.phase && isequal(d1.sr, d2.sr) && n1 == n2), 0};
pS = set_rear_caution(p, 5.0);
rows(end+1, :) = {'A  set_rear_caution: switch-off - on [m]', p.thr.hysteresis, pS.thr.rear_caution_off - pS.thr.rear_caution, 1e-12};

%% B. Hand check with drawn drivers, error-free sensors
for i = 1:2
    dr = o2b_draw(p1, i, 1);
    pr = set_rear_caution(dr.pd, p.thr.rear_caution);
    o = simulate_run(pr, o2_run(pr, 'rear', p.o2.speeds_kmh(end), sr0, 0));
    m = o2_margins(o, pr);
    tresp = round((dr.drv.reaction + dr.drv.brake_lag) / dt) * dt;     % whole steps (A44)
    tag = sprintf('B  run %d (%.2f s, %.2f s, %.2f m/s^2):', i, dr.drv.reaction, dr.drv.brake_lag, dr.drv.decel);
    rows(end+1, :) = {[tag ' room'], m.caution.rear - v * tresp - tail(v, v_c, dr.drv.decel) - p.thr.rear_stop, m.room, 1e-6}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' final'], m.stop.rear - v_c * tresp - v_c^2 / (2 * dr.drv.decel), m.final_rear, 1e-6}; %#ok<AGROW>
end

%% C. Worst corner of the draws (A44), error-free sensors
pW = p1;  w = p.o2.worst_drv;
pW.drv.reaction_time = w.reaction;  pW.drv.brake_lag = w.brake_lag;  pW.drv.decel = w.decel;
pW.drv.lamp_response = w.reaction + w.brake_lag;
MC = cell(1, nT);
for t = 1:nT
    pr = set_rear_caution(pW, thrs(t));
    o = simulate_run(pr, o2_run(pr, 'rear', p.o2.speeds_kmh(end), sr0, 0));
    MC{t} = o2_margins(o, pr);
    if isnan(MC{t}.room), continue; end        % crawl never reached (contact first)
    rows(end+1, :) = {sprintf('C  worst corner, caution %.2f m: room = hand [m]', thrs(t)), ...
                      MC{t}.caution.rear - v * (w.reaction + w.brake_lag) - tail(v, v_c, w.decel) - p.thr.rear_stop, ...
                      MC{t}.room, 1e-6}; %#ok<AGROW>
end
contC = cellfun(@(m) m.contact, MC);
rows(end+1, :) = {'C  worst corner: contacts never rise with threshold', 1, yes(all(diff(contC) <= 0)), 0};

%% D. Main sweep
tic;
RD = cell(1, nT);
for t = 1:nT
    f_ck = fullfile(ck_dir, sprintf('main_%.2f.mat', thrs(t)));
    RD{t} = run_batch(@(i) o2b_one_run(p1, i, thrs(t), 1), n, ...
                      struct('file', f_ck, 'label', sprintf('D caution %.2f m', thrs(t))));
end
tD = toc;
drawsD = cellfun(@(R) [[R.reaction]; [R.brake_lag]; [R.decel]; [R.L]; [R.phase]], RD, 'UniformOutput', false);
same = true;  for t = 2:nT, same = same && isequal(drawsD{t}, drawsD{1}); end
rows(end+1, :) = {'D  every threshold has all runs', nT * n, sum(cellfun(@numel, RD)), 0};
rows(end+1, :) = {'D  same draws at every threshold (CRN)', 1, yes(same), 0};
contD = cellfun(@(R) sum([R.contact]), RD);
rows(end+1, :) = {'D  contacts never rise with threshold', 1, yes(all(diff(contD) <= 0)), 0};

%% E. Sensitivity: every driver sigma x 2
tic;
tE_thr = p.o2.sens_thr;  nE = numel(tE_thr);  RE = cell(1, nE);
for t = 1:nE
    f_ck = fullfile(ck_dir, sprintf('sens_%.2f.mat', tE_thr(t)));
    RE{t} = run_batch(@(i) o2b_one_run(p1, i, tE_thr(t), p.o2.spread_factor_sens), n, ...
                      struct('file', f_ck, 'label', sprintf('E caution %.2f m, sd x %d', tE_thr(t), p.o2.spread_factor_sens)));
end
tE = toc;
tD1 = find(abs(thrs - tE_thr(1)) < 1e-9);
devD = [[RD{tD1}.reaction] - mu(1); [RD{tD1}.brake_lag] - mu(2); [RD{tD1}.decel] - mu(3)];
devE = [[RE{1}.reaction] - mu(1); [RE{1}.brake_lag] - mu(2); [RE{1}.decel] - mu(3)];
rows(end+1, :) = {'E  same runs with every deviation doubled (max err)', 0, max(abs(devE(:) - 2 * devD(:))), 1e-12};
contE = cellfun(@(R) sum([R.contact]), RE);
rows(end+1, :) = {'E  contacts never rise with threshold', 1, yes(all(diff(contE) <= 0)), 0};

%% Result by the fixed rule
zero_from = @(c) find(arrayfun(@(k) all(c(k:end) == 0), 1:numel(c)), 1);
kD = zero_from(contD);  kC = zero_from(contC);  kE = zero_from(contE);

%% Print
fprintf('\nStep 7b O2 rear caution sweep   (%s)   %s mode\n', p.version, mode_str);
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

fprintf('\nC  worst corner (A44: reaction %.1f s, lag %.1f s, decel %.1f m/s^2), error-free sensors, 4 km/h\n', ...
        w.reaction, w.brake_lag, w.decel);
fprintf('   %-9s %9s %9s %9s %9s %9s %6s\n', 'caution', 'rc lamp', 'room', 'v@1.0m', 'v@stop', 'min rear', 'cont');
for t = 1:nT
    m = MC{t};
    fprintf('   %-9.2f %9.3f %9.3f %9.2f %9.2f %9.3f %6d\n', thrs(t), m.caution.rear, m.room, 3.6 * m.v_line, ...
            3.6 * m.stop.v, m.min_rear, m.contact);
end
fprintf('   Smallest zero-contact caution for the worst corner: %s\n', o2b_thr_str(kC, thrs));

o2b_print_sweep('D  main sweep (A39 spreads)', RD, thrs, n, p);
fprintf('   Driver draws: reaction %.2f-%.2f s, lag %.2f-%.2f s, decel %.2f-%.2f m/s^2\n', ...
        min([RD{1}.reaction]), max([RD{1}.reaction]), min([RD{1}.brake_lag]), max([RD{1}.brake_lag]), ...
        min([RD{1}.decel]), max([RD{1}.decel]));
fprintf('   RESULT (rule fixed before running): smallest zero-contact rear caution = %s\n', o2b_thr_str(kD, thrs));
if ~isempty(kD)
    r3 = rule_of_three(n, 0, p.req.R5_false_rate);
    fprintf('   At that value: 0 contacts in %d runs -> contact rate < %.2f %% at 95 %% (exact bound).\n', n, 100 * r3.upper95);
end
o2b_print_sweep(sprintf('E  sensitivity: every driver sd x %d', p.o2.spread_factor_sens), RE, tE_thr, n, p);
fprintf('   Smallest zero-contact rear caution with doubled spreads: %s\n', o2b_thr_str(kE, tE_thr));
fprintf('Run times: D %.0f s, E %.0f s\n', tD, tE);

%% CSV of every run
allR = [[RD{:}], [RE{:}]];
f_csv = fullfile(res_dir, ['O2b_sweep' sfx '.csv']);
fid = fopen(f_csv, 'w');
fn = fieldnames(allR);
fprintf(fid, '%s\n', strjoin(fn', ','));
for k = 1:numel(allR)
    c = cell(1, numel(fn));
    for j = 1:numel(fn)
        x = allR(k).(fn{j});
        if ischar(x), c{j} = x; else, c{j} = sprintf('%.6g', x); end
    end
    fprintf(fid, '%s\n', strjoin(c, ','));
end
fclose(fid);
fprintf('Saved %s (%d runs)\n', f_csv, numel(allR));

%% Figures
fig = figure('Visible', 'off', 'Position', [100 100 1100 750]);
subplot(2, 2, 1);
plot(thrs, 100 * contD / n, 'o-', tE_thr, 100 * contE / n, 's--', thrs, 100 * contC, 'x:', 'LineWidth', 1.3);
grid on;  box on;  xlabel('rear caution distance (m)');  ylabel('runs with contact (%)');
legend({'main (A39)', sprintf('sd x %d', p.o2.spread_factor_sens), 'worst corner (A44, 1 run)'}, 'Location', 'northeast');
title('contact against rear caution distance');
subplot(2, 2, 2);
q = @(R, qq) pct([R.room], qq);
plot(thrs, cellfun(@(R) min([R.room]), RD), 'o-', thrs, cellfun(@(R) q(R, 5), RD), 's-', ...
     thrs, cellfun(@(R) q(R, 50), RD), 'd-', 'LineWidth', 1.3);
hold on;  plot(thrs([1 end]), [0 0], 'k-');  hold off;
grid on;  box on;  xlabel('rear caution distance (m)');  ylabel('room when crawl reached (m)');
legend({'smallest', '5th percentile', 'median'}, 'Location', 'northwest');
title('main sweep: caution-to-crawl room (CA2 §6.3: 0.03 m)');
subplot(2, 2, 3);
plot(thrs, cellfun(@(R) min([R.min_rear]), RD), 'o-', thrs, cellfun(@(R) pct([R.final_rear], 50), RD), 'd-', 'LineWidth', 1.3);
hold on;  plot(thrs([1 end]), [0 0], 'k-');  hold off;
grid on;  box on;  xlabel('rear caution distance (m)');  ylabel('rear gap (m)');
legend({'smallest rear gap', 'median final gap'}, 'Location', 'northwest');
title('main sweep: rear gap at the end (CA2 §6.2: 0.20-0.50 m)');
subplot(2, 2, 4);
R = RD{1};
scatter([R.reaction] + [R.brake_lag], [R.decel], 18, [R.room], 'filled');
colorbar;  grid on;  box on;  xlabel('reaction + brake lag (s)');  ylabel('deceleration (m/s^2)');
title(sprintf('room (colour) against driver draws, caution %.2f m', thrs(1)));
f_fig = fullfile(res_dir, ['O2b_sweep' sfx '.png']);
print(fig, f_fig, '-dpng', '-r150');  close(fig);
fprintf('Saved %s\n', f_fig);
% Closest call of the main sweep: smallest rear gap at any time.
mins = cellfun(@(R) [R.min_rear], RD, 'UniformOutput', false);
[~, kk] = min([mins{:}]);  tk = ceil(kk / n);  ik = RD{tk}(kk - (tk - 1) * n).i;
[rowK, outK] = o2b_one_run(p1, ik, thrs(tk), 1);
f_run = fullfile(res_dir, ['O2b_closest_run' sfx '.png']);
fig = plot_run(outK, set_rear_caution(p1, thrs(tk)), f_run);  close(fig);
fprintf('Closest call: run %d at caution %.2f m, smallest rear gap %.3f m. Saved %s\n', ik, thrs(tk), rowK.min_rear, f_run);
fprintf('By eye (MATLAB): [~, out] = o2b_one_run(p1, %d, %.2f, 1); animate_run(out, set_rear_caution(p1, %.2f))\n', ...
        ik, thrs(tk), thrs(tk));

clear o2b_quick                                % next run is a full run unless set again
if n_fail > 0
    error('Step 7b check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
