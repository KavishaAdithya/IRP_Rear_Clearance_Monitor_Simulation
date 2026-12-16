% S6_scoring  Step 6 check: score_run and rule_of_three (Guide §6, §8 step 6).
%   score_run reads the run log only. Rules (Guide §6, §9 decisions 2-3):
%   false (shown, true gap > threshold + 15 cm), missed (absent > 0.5 s after
%   the true crossing, true gap < threshold - 15 cm), grey zone (within 15 cm:
%   a pass, counted), strict versions, contact (rear or side, always a
%   failure), latency from the MEASURED crossing <= 0.5 s (R1/R2 as worded in
%   CA2; user decision 2026-12-16) with the true-crossing latency reported.
%   Parts:
%     A  hand-made logs (s6_synth): clean run; forced false; forced miss;
%        grey-zone warning; forced rear contact and side contact; three false
%        episodes count once
%     B  latency: reading 10 cm high (measured 0.22 s, true 1.31 s: pass);
%        lamp 0.6 s after the measured crossing inside the grey band: fail
%     C  chatter
%     D  rule_of_three: 600 / 0 at 0.5 % (R8), 150 / 0 at 2 % (R5),
%        599 runs, one failure (exact bound checked against the formula)
%     E  real closed-loop runs (step 5d): typical, worst, start above the
%        limit (off-target), straight truck with realistic sensors. Logged
%        monitor readings = replay; latency = S5d hand value
%     F  plot_run and animate_run write their figures
%   Output: printed tables, results/S6_plot_run.png, results/S6_animate_last.png.
%   Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
dt = p.sim.dt;  LP = p.lamp;  seed = p.runs.seed_base;
rows = {};
yes = @(c) double(logical(c));
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;

%% A. Hand-made logs
% Base: rear gap 6.0 m falling at 0.5 m/s to 0.4 m; lateral 2.0 m (no lateral
% warning). Lamp from the truth 0.25 s late (d = 25 steps).
K = 1121;  tA = (0:K-1)' * dt;
rearA = 6.0 - 0.5 * tA;  latA = 2.0 * ones(K, 1);  d = 25;
lampA = LP.CLEAR * ones(K, 1);
rc = [false(d, 1); rearA(1:end-d) < p.thr.rear_caution];
rs = [false(d, 1); rearA(1:end-d) < p.thr.rear_stop];
lampA(rc) = LP.REAR_CAUTION;  lampA(rs) = LP.REAR_STOP;
% Hand latency for the rear caution: measured = first scan (every 10th step)
% below 4.0 m; lamp = true crossing step + 25.
kc = find(rearA < p.thr.rear_caution, 1);
sk = 10:10:K;  ks = sk(find(rearA(sk) < p.thr.rear_caution, 1));
hand_meas = tA(kc + d) - tA(ks);

s = score_run(s6_synth(rearA, latA, lampA, [0 0], p), p);
rows(end+1, :) = {'A1 clean: false / missed / contact / latency fails', 0, s.false + s.missed + s.contact + s.lat_fail, 0};
rows(end+1, :) = {'A1 clean: grey-zone episodes', 0, s.grey, 0};
rows(end+1, :) = {'A1 rear caution latency, measured (hand) [s]', hand_meas, s.lat_meas(2), 1e-9};
rows(end+1, :) = {'A1 rear caution latency, true (hand 0.25 s) [s]', d * dt, s.lat_true(2), 1e-9};

L = lampA;  L(101:150) = LP.REAR_CAUTION;                   % truth 5.50-5.25 m > 4.15 m
s = score_run(s6_synth(rearA, latA, L, [0 0], p), p);
rows(end+1, :) = {'A2 forced false: false', 1, s.false, 0};
rows(end+1, :) = {'A2 forced false: strict false', 1, s.false_strict, 0};
rows(end+1, :) = {'A2 forced false: run fails', 1, s.fail, 0};

L = LP.CLEAR * ones(K, 1);                                   % never warns
s = score_run(s6_synth(rearA, latA, L, [0 0], p), p);
rows(end+1, :) = {'A3 forced miss: missed', 1, s.missed, 0};
rows(end+1, :) = {'A3 forced miss: latency fail (never lit)', 1, s.lat_fail, 0};
rows(end+1, :) = {'A3 forced miss: no false', 0, s.false, 0};

L = lampA;  L(rearA < 4.10 & L == LP.CLEAR) = LP.REAR_CAUTION;  % lit at true 4.10 m, 10 cm early
s = score_run(s6_synth(rearA, latA, L, [0 0], p), p);
rows(end+1, :) = {'A4 lit at true 4.10 m: false (grey zone = pass)', 0, s.false, 0};
rows(end+1, :) = {'A4 ... strict false', 1, s.false_strict, 0};
rows(end+1, :) = {'A4 ... grey-zone episodes', 1, s.grey, 0};

rearC = 6.0 - 0.5 * (0:1300)' * dt;  latC = 2.0 * ones(size(rearC));   % ends at -0.5 m
LC = LP.CLEAR * ones(size(rearC));
LC([false(d, 1); rearC(1:end-d) < p.thr.rear_caution]) = LP.REAR_CAUTION;
LC([false(d, 1); rearC(1:end-d) < p.thr.rear_stop]) = LP.REAR_STOP;
s = score_run(s6_synth(rearC, latC, LC, [0 0], p), p);
rows(end+1, :) = {'A5 forced rear contact: contact, run fails', 2, s.contact + s.fail, 0};
latD = linspace(2.0, -0.01, K)';                             % side reaches the wall
s = score_run(s6_synth(6 * ones(K, 1), latD, LP.CLEAR * ones(K, 1), [0 0], p), p);
rows(end+1, :) = {'A5 forced side contact: contact', 1, s.contact, 0};

L = lampA;  L(101:120) = LP.REAR_CAUTION;  L(151:170) = LP.REAR_CAUTION;  L(201:220) = LP.REAR_CAUTION;
s = score_run(s6_synth(rearA, latA, L, [0 0], p), p);
rows(end+1, :) = {'A6 three false episodes: counted', 3, s.false_events, 0};
rows(end+1, :) = {'A6 ... manoeuvre counts once', 1, s.false, 0};

%% B. Latency from the measured crossing
% Rear gap 4.6 m falling at 0.1 m/s (slow, like the lateral gap at crawl);
% true crossing 4.0 m at 6.00 s.
KB = 1101;  tB = (0:KB-1)' * dt;  rearB = 4.6 - 0.1 * tB;  latB = 2.0 * ones(KB, 1);
% B1: LiDAR reads 10 cm high, so the 2-scan confirmation starts at the first
% scan with truth < 3.90 m; the lamp comes 0.22 s after it.
skB = 10:10:KB;  tmB = tB(skB(find(rearB(skB) + 0.10 < p.thr.rear_caution, 1)));
L = LP.CLEAR * ones(KB, 1);  L(tB >= tmB + 0.22 - 1e-9) = LP.REAR_CAUTION;
klB = find(L == LP.REAR_CAUTION, 1);
s = score_run(s6_synth(rearB, latB, L, [0.10 0], p), p);
rows(end+1, :) = {'B1 reads 10 cm high: measured latency [s]', 0.22, s.lat_meas(2), 1e-9};
kcB = find(rearB < p.thr.rear_caution - 1e-9, 1);           % true crossing (about 6.00 s)
rows(end+1, :) = {'B1 ... true latency (hand) [s]', tB(klB) - tB(kcB), s.lat_true(2), 1e-9};
rows(end+1, :) = {'B1 ... overshoot = 4.0 - truth at the lamp [m]', 4.0 - rearB(klB), s.overshoot(2), 1e-9};
rows(end+1, :) = {'B1 ... passes (no latency fail, no missed)', 0, s.lat_fail + s.missed, 0};
rows(end+1, :) = {'B1 ... strict missed (absent below 4.0 m)', 1, s.missed_strict, 0};
% B2: no offset; the lamp comes 0.6 s after the measured crossing (truth
% then 3.93 m, inside the grey band): a latency failure, not absorbed.
tmB2 = tB(skB(find(rearB(skB) < p.thr.rear_caution, 1)));
L = LP.CLEAR * ones(KB, 1);  L(tB >= tmB2 + 0.6 - 1e-9) = LP.REAR_CAUTION;
s = score_run(s6_synth(rearB, latB, L, [0 0], p), p);
rows(end+1, :) = {'B2 lamp 0.6 s after measured: latency [s]', 0.6, s.lat_meas(2), 1e-9};
rows(end+1, :) = {'B2 ... latency fail, run fails', 2, s.lat_fail + s.fail, 0};
rows(end+1, :) = {'B2 ... not a missed warning (grey band)', 0, s.missed, 0};

%% C. Chatter: caution 1.00-1.99 s, clear 2.00-2.49 s, caution again
KC = 401;  rearCh = 4.02 * ones(KC, 1);  latCh = 2.0 * ones(KC, 1);
L = LP.CLEAR * ones(KC, 1);  L(101:200) = LP.REAR_CAUTION;  L(251:end) = LP.REAR_CAUTION;
s = score_run(s6_synth(rearCh, latCh, L, [0 0], p), p);
rows(end+1, :) = {'C  caution left and back within 0.5 s: chatter', 1, s.chatter, 0};
rows(end+1, :) = {'C  ... shown at 4.02 m: grey episodes, no false', 2, s.grey + s.false, 0};

%% D. Rule of three (CA2 §6.10)
r = rule_of_three(600, 0, 0.005);
rows(end+1, :) = {'D  R8: runs needed 3 / 0.5 %', 600, r.n_needed, 0};
rows(end+1, :) = {'D  R8: 600 runs, 0 failures -> shown', 1, r.pass, 0};
rows(end+1, :) = {'D  R8: exact bound 1 - 0.05^(1/600)', 1 - 0.05^(1/600), r.upper95, 1e-12};
r5 = rule_of_three(150, 0, 0.02);
rows(end+1, :) = {'D  R5: 150 runs, 0 failures -> shown', 1, r5.pass, 0};
r = rule_of_three(599, 0, 0.005);
rows(end+1, :) = {'D  599 runs -> not shown', 0, r.pass, 0};
r1 = rule_of_three(600, 1, 0.005);
rows(end+1, :) = {'D  1 failure in 600 -> not shown', 0, r1.pass, 0};
u = r1.upper95;
rows(end+1, :) = {'D  1 failure: P(X <= 1 | 600, bound) = 0.05', 0.05, (1 - u)^600 + 600 * u * (1 - u)^599, 1e-9};

%% E. Real closed-loop runs (step 5d)
L20 = p.veh.container_len_20ft;  L40 = p.veh.container_len_40ft;
caseE = {'typical 20 ft 1.5/5, start 1.2', deg2rad(1.5), deg2rad(5), L20, 1.2, 'nominal';
         'worst 40 ft 3/10, start 1.2',    p.veh.yaw_max, p.veh.articulation_max, L40, 1.2, 'nominal';
         'typical, start above the limit', deg2rad(1.5), deg2rad(5), L20, NaN, 'nominal';
         'straight f = 0, start 0.5',      0, 0, L20, p.thr.lat_stop, 'random'};
SE = cell(size(caseE, 1), 1);  OE = cell(size(caseE, 1), 1);
tic;
for c = 1:size(caseE, 1)
    run = s5d_run(p1, caseE{c, 2}, caseE{c, 3}, caseE{c, 4}, 0, caseE{c, 5});
    if isnan(run.y0), [~, hi] = start_y0_range(p, run);  run.y0 = hi + 0.10; end
    rng(seed + 900 + c, 'twister');
    run.sr = sensor_realisation(p1, caseE{c, 6});
    OE{c} = simulate_run(p1, run);
    SE{c} = score_run(OE{c}, p1);
end
tE = toc;
o = OE{1};  E = monitor_replay(o, p1);
same = isequaln(o.mon.lamp, E.lamp) && isequaln(o.mon.rear_gap, E.rear_gap) && ...
       isequaln(o.mon.corner_gap, E.corner_gap) && isequaln(o.mon.t_meas, E.t_meas) && ...
       isequal(o.mon.w_rng_c, E.w_rng_c) && isequal(o.mon.w_rng_s, E.w_rng_s);
rows(end+1, :) = {'E  logged monitor readings = replay', 1, yes(same), 0};
W = s5b_warn_table(o, E, p1);
rows(end+1, :) = {'E  typical: lat stop measured latency = S5d [s]', W(3, 7), SE{1}.lat_meas(3), 1e-9};
rows(end+1, :) = {'E  typical: rear stop measured latency = S5d [s]', W(4, 7), SE{1}.lat_meas(4), 1e-9};
for c = 1:size(caseE, 1)
    rows(end+1, :) = {sprintf('E%d no contact, no failure', c), 0, SE{c}.contact + SE{c}.fail, 0};   %#ok<AGROW>
    rows(end+1, :) = {sprintf('E%d ends at the final stop', c), 1, yes(strcmp(SE{c}.reason, 'stopped')), 0}; %#ok<AGROW>
end
rows(end+1, :) = {'E3 above the limit: off-target dock', 1, SE{3}.off_target, 0};
rows(end+1, :) = {'E1/E2/E4 dock acceptable', 0, SE{1}.off_target + SE{2}.off_target + SE{4}.off_target, 0};

%% F. Figures
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f1 = fullfile(res_dir, 'S6_plot_run.png');  f2 = fullfile(res_dir, 'S6_animate_last.png');
if exist(f1, 'file'), delete(f1); end
if exist(f2, 'file'), delete(f2); end
fig = plot_run(OE{2}, p1, f1);  close(fig);
fig = animate_run(OE{2}, p1, struct('visible', false, 'every', 50, 'file', f2));  close(fig);
rows(end+1, :) = {'F  plot_run and animate_run figures written', 2, exist(f1, 'file') / 2 + exist(f2, 'file') / 2, 0};

%% Print
fprintf('\nStep 6 scoring   (%s)\n', p.version);
fprintf('%-52s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 92));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};
    pass = abs(dv) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-52s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 92));

fprintf('\nD  rule of three\n   R8: %s\n   R5: %s\n   %s\n', r.text, r5.text, r1.text);

fprintf('\nE  real closed-loop runs, score_run (%.0f s)\n', tE);
fprintf('   %-32s %4s %5s %4s %5s %4s %5s %7s %18s %18s %12s %8s %8s %5s\n', 'run', 'cont', 'false', 'miss', ...
        'latF', 'grey', 'f-st', 'm-st', 'lat meas ms (max)', 'lat true ms (max)', 'overshoot cm', ...
        'rear m', 'lat m', 'offT');
for c = 1:size(caseE, 1)
    s = SE{c};
    fprintf('   %-32s %4d %5d %4d %5d %4d %5d %7d %18.0f %18.0f %12.1f %8.3f %8.3f %5d\n', caseE{c, 1}, ...
            s.contact, s.false, s.missed, s.lat_fail, s.grey, s.false_strict, s.missed_strict, ...
            1000 * s.max_lat_meas, 1000 * s.max_lat_true, 100 * s.max_overshoot, s.final_rear, ...
            s.final_lat, s.off_target);
end
fprintf('   Per warning [lat caution, rear caution, lat stop, rear stop], typical run:\n');
fprintf('      measured latency ms: %s\n', sprintf('%6.0f ', 1000 * SE{1}.lat_meas));
fprintf('      true latency ms:     %s\n', sprintf('%6.0f ', 1000 * SE{1}.lat_true));
fprintf('   (R1/R2 latency is from the MEASURED crossing, as CA2 words R2; true latency reported.)\n');
fprintf('Saved %s\nSaved %s\n', f1, f2);
fprintf('By eye (MATLAB): animate_run(out, p) plays a run back; see the S6 note in CLAUDE.md.\n');

if n_fail > 0
    error('Step 6 check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
