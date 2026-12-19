% S5b_warning_logic  Build step 5b: the warning logic (open loop).
%   The 5a estimates go through warning_logic.m every 10 ms and become one
%   lamp state (CA2 Table 09). Nothing feeds back to the driver yet (step 5c).
%   Rules: thresholds R1/R2, 5 cm hysteresis and 2-scan confirmation (§6.9),
%   smaller gap wins (§5.3), degraded when a gap is missing (R4, Table 16),
%   delays A32, lamp dark at start A33, priority D10 (changed by D17).
%   Checks:
%     A  hand tests on made-up inputs: switching points, hysteresis, 2-scan
%        rule, priority, start-up, lost rear face -> degraded within 300 ms
%     B  error-free sensors with real timing: worst run (40 ft, 3 deg / 10 deg)
%        and a test run docked at 0.3 m (so the lateral stop really fires).
%        Each lamp change lands on the step the rules predict (hand rule from
%        the estimates); latency from the moment the gap was MEASURED below the
%        threshold <= 270 ms (Table 13); from the TRUE crossing <= 0.5 s;
%        each ranger's own latency <= 80 ms (Table 13)
%     C  realistic sensors: typical and worst run x 10 LiDAR timing phases.
%        Latency <= 0.5 s; zero false / missed warnings under the Guide §6
%        grey-zone rule; no degraded in healthy runs. Strict counts, grey-zone
%        counts and lamp chatter are reported.
%     D  the replay is repeatable
%   Helpers in analysis/: s5b_feed, s5b_make_run, s5b_warn_table,
%   s5b_ranger_latency, s5b_score_lamp (light scoring; step 6 writes score_run),
%   lamp_covers.
%   Output: printed tables, results/S5b_warning_logic.png. Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
seed = p.runs.seed_base;
L20 = p.veh.container_len_20ft;  L40 = p.veh.container_len_40ft;
dt = p.sim.dt;  LP = p.lamp;
rows = {};
yes = @(c) double(logical(c));
W_names = {'lat caution', 'rear caution', 'lat stop', 'rear stop'};
FAR = [10, 3];                         % made-up gaps well clear of every threshold [rear, corner]

%% A. Hand tests on made-up inputs
% s5b_feed() runs warning_logic over K steps. rngG: K x 4 ranger gaps. scanG:
% K x 2 [rear, corner] used on scan steps (every 10th step, k = 10, 20, ...);
% NaN rear = scan without the rear face. Returns the lamp per step.
% Start-up: the first scan with the face (step 10) sets the LiDAR flags
% (A33 as changed in step 9.0, D20), + 7 steps delay -> lamp leaves OFF at
% step 17 (was 27 with 2 confirming scans).
K = 400;
base_r = 2.0 * ones(K, 4);  base_s = repmat(FAR, K, 1);
lampA = s5b_feed(base_r, base_s, p);
k_on = find(lampA ~= LP.OFF, 1);
rows(end+1, :) = {'A  start-up: lamp dark until step (1st scan + 7)', 17, k_on, 0};
rows(end+1, :) = {'A  then clear (green) with both gaps far', 1, yes(all(lampA(k_on:end) == LP.CLEAR)), 0};

% A2: ranger L2 below 1.5 m at step 101 -> flag at 101 -> lamp at 104 (+30 ms).
% 1.52 m (inside the 5 cm band) keeps it; 1.56 m from step 201 drops the flag,
% which leaves the lamp path at 204; the trigger was last seen at step 203, and
% the 1 s switch-off hold (A49, D20) keeps the caution until step 303.
r = base_r;  r(101:200, 2) = 1.49;  r(121:200, 2) = 1.52;  r(201:end, 2) = 1.56;
la = s5b_feed(r, base_s, p);
rows(end+1, :) = {'A  ranger 1.49 m: lateral caution at step 104', 104, find(la == LP.LAT_CAUTION, 1), 0};
rows(end+1, :) = {'A  ranger 1.52 m (in band): caution kept', 1, yes(all(la(124:203) == LP.LAT_CAUTION)), 0};
rows(end+1, :) = {'A  ranger 1.56 m: cleared at step 303 (1 s hold)', 303, 104 + find(la(105:end) == LP.CLEAR, 1), 0};
r = base_r;  r(101:end, 1) = 0.49;
la = s5b_feed(r, base_s, p);
rows(end+1, :) = {'A  ranger 0.49 m: lateral stop at step 104', 104, find(la == LP.LAT_STOP, 1), 0};

% A3: one LiDAR scan at 3.9 m (step 100), then 4.5 m: no rear caution.
%     Two scans at 3.9 m (steps 200, 210): caution at 210 + 7 = 217.
s = base_s;  s(100, 1) = 3.9;  s(110:199, 1) = 4.5;  s(200:end, 1) = 3.9;
la = s5b_feed(base_r, s, p);
rows(end+1, :) = {'A  one-scan LiDAR dip: no rear caution before 200', 0, sum(la(1:199) == LP.REAR_CAUTION), 0};
rows(end+1, :) = {'A  two scans below 4.0 m: rear caution at 217', 217, find(la == LP.REAR_CAUTION, 1), 0};

% A4: switch-off needs > 4.05 m on 2 scans in a row. On from 3.9 m (steps
%     10..), 4.03 m (in band) at 100-149, 4.06 m at 150 only, 3.9 m at 160,
%     4.06 m from 200: flag off at scan 210, + 7 = 217 at the lamp; last seen
%     at 216, so the 1 s hold (A49, D20) clears it at 316.
s = base_s;  s(:, 1) = 3.9;  s(100:149, 1) = 4.03;  s(150:159, 1) = 4.06;  s(160:199, 1) = 3.9;
s(200:end, 1) = 4.06;
la = s5b_feed(base_r, s, p);
rows(end+1, :) = {'A  4.03 m and a single 4.06 m: caution kept', 1, yes(all(la(30:216) == LP.REAR_CAUTION)), 0};
rows(end+1, :) = {'A  two scans above 4.05 m: cleared at step 316 (1 s hold)', 316, 216 + find(la(217:end) == LP.CLEAR, 1), 0};

% A5: priority (D10). Rear stop + lateral stop -> rear stop; lateral stop +
%     rear caution -> lateral stop; rear + lateral caution -> rear caution.
s = base_s;  s(:, 1) = 0.9;  r = base_r;  r(:, 1) = 0.4;
la = s5b_feed(r, s, p);
rows(end+1, :) = {'A  rear stop + lateral stop -> rear stop', LP.REAR_STOP, la(end), 0};
s(:, 1) = 3.0;  la = s5b_feed(r, s, p);
rows(end+1, :) = {'A  lateral stop + rear caution -> lateral stop', LP.LAT_STOP, la(end), 0};
r(:, 1) = 1.2;  la = s5b_feed(r, s, p);
rows(end+1, :) = {'A  rear + lateral caution -> rear caution', LP.REAR_CAUTION, la(end), 0};
% D17: degraded ranks above lateral stop (rear face lost, ranger 0.4 m).
s = base_s;  s(201:end, 1) = NaN;  r = base_r;  r(:, 1) = 0.4;  la = s5b_feed(r, s, p);
rows(end+1, :) = {'A  lateral stop + degraded -> degraded (D17)', LP.DEGRADED, la(end), 0};
% D24: degraded ranks above rear stop too. Rear face at 0.9 m (rear stop);
%     a confirmed sensor fault from step 201 (fault input fi.deg, as from
%     fault_layers, CA2 §7.5) -> degraded after the 20 ms lamp delay, step 203.
s = base_s;  s(:, 1) = 0.9;  mon = monitor_init(p);  la = NaN(K, 1);
for k = 1:K
    sc = [];
    if mod(k, p.sim.lid_every) == 0
        sc = struct('lid_ok', true, 'rear_gap', s(k, 1), 'corner_gap', s(k, 2));
    end
    fi = struct('deg', k >= 201, 'lid_excl', false);
    [mon, wo] = warning_logic(mon, (k - 1) * dt, base_r(k, :), sc, p, fi);
    la(k) = wo.lamp;
end
rows(end+1, :) = {'A  rear stop before the fault', LP.REAR_STOP, la(200), 0};
rows(end+1, :) = {'A  rear stop + fault: degraded at step 203 (D24)', 203, find(la == LP.DEGRADED, 1), 0};

% A6: rear face lost after the scan at step 200 (rangers still read).
%     Missing at 200 + 0.2 s = step 220; lamp degraded at 222 (+20 ms, Table 14):
%     220 ms after the last good scan, inside the 300 ms R4 limit.
%     With a lateral caution on (ranger 1.2 m) degraded still wins (D10).
s = base_s;  s(201:end, 1) = NaN;  r = base_r;  r(:, 3) = 1.2;
la = s5b_feed(r, s, p);
k_deg = find(la == LP.DEGRADED, 1);
rows(end+1, :) = {'A  rear face lost: degraded at step 222', 222, k_deg, 0};
rows(end+1, :) = {'A  degraded within 300 ms of the last face (R4)', 1, yes((k_deg - 200) * dt <= p.lat.fault_max), 0};
rows(end+1, :) = {'A  never clear once the face is lost', 0, sum(la(201:end) == LP.CLEAR), 0};
% A7: a single scan without the face (step 200) is not a fault.
s = base_s;  s(200:209, 1) = NaN;
la = s5b_feed(base_r, s, p);
rows(end+1, :) = {'A  one scan without the face: no degraded', 0, sum(la == LP.DEGRADED), 0};
% A8 (step 9.0, D20, A33): corner read right on the 0.5 m line, alternating
%     0.49 / 0.51 m scan by scan from the start (O6 run 139). The first scan
%     (step 10, 0.49 m) sets the flags: lamp on at step 17 with the lateral
%     stop. With 2 confirming scans first, no flag could ever be confirmed.
s = base_s;  odd = mod(floor((1:K)' / 10), 2) == 1;
s(:, 2) = 0.51;  s(odd, 2) = 0.49;
la = s5b_feed(base_r, s, p);
rows(end+1, :) = {'A  corner on the 0.5 m line from start: lamp on at 17', 17, find(la ~= LP.OFF, 1), 0};
rows(end+1, :) = {'A  ... and it shows the lateral stop', LP.LAT_STOP, la(17), 0};
% A9 (step 9.0, D20, A49): ranger L4 at 0.49 / 0.56 m in turns of 20 steps from
%     step 101 to 300 (a gap parked inside the 5 cm band). Lateral stop from
%     104; the 1 s hold keeps it steady (no stop/caution flicker); after the
%     last 0.49 m block (ends 280, seen at the lamp until 283) it clears 1 s later.
r = base_r;  blk = mod(floor(((1:K)' - 101) / 20), 2) == 0;
r(101:300, 4) = 0.56;  r(101:300, 4) = r(101:300, 4) - 0.07 * blk(101:300);
la = s5b_feed(r, base_s, p);
rows(end+1, :) = {'A  L4 0.49/0.56 m in turns: lateral stop steady 104-300', 1, yes(all(la(104:300) == LP.LAT_STOP)), 0};

%% B. Error-free sensors, real timing
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;
pT = p1;  pT.dock.lat_gap_target = 0.30;     % test dock only: makes the lateral stop fire
caseB = {'worst run (40 ft, 3/10 deg)', p1;  'test dock 0.3 m (40 ft, 3/10 deg)', pT};
LB = cell(2, 1);
lat_rng = [];                                % ranger-path latencies [s]
for c = 1:2
    pc = caseB{c, 2};
    run = s5b_make_run(pc, p.veh.yaw_max, p.veh.articulation_max, L40, 0);
    run.sr = sensor_realisation(pc, 'nominal');
    out = simulate_run(pc, run);
    E = monitor_replay(out, pc);
    LB{c} = struct('out', out, 'E', E);
    W = s5b_warn_table(out, E, pc);
    for j = 1:size(W, 1)
        if isnan(W(j, 2)), continue; end
        nm = sprintf('B%d %s: ', c, W_names{j});
        rows(end+1, :) = {[nm 'lamp step = hand rule'], W(j, 3), W(j, 4), 0};
        rows(end+1, :) = {[nm 'latency <= 0.5 s (R1/R2)'], 1, yes(W(j, 5) <= p.lat.warning_max), 0};
        if ~isnan(W(j, 7))
            rows(end+1, :) = {[nm 'measured-to-lamp <= 270 ms'], 1, yes(W(j, 7) <= W(j, 6) + 1e-9), 0};
        end
    end
    rows(end+1, :) = {sprintf('B%d no degraded', c), 0, sum(E.lamp == LP.DEGRADED), 0};
    LB{c}.W = W;
    lat_rng = [lat_rng; s5b_ranger_latency(out, E, pc)];     %#ok<AGROW>
end
rows(end+1, :) = {'B  ranger latencies found (crossings at L1-L4)', 1, yes(~isempty(lat_rng)), 0};
rows(end+1, :) = {'B  every ranger latency <= 80 ms (Table 13)', 1, ...
                  yes(all(lat_rng(:, 1) <= p.lat.ranger_path + 1e-9)), 0};
rows(end+1, :) = {'B2 lateral stop shown (0.3 m dock)', 1, yes(any(LB{2}.E.lamp == LP.LAT_STOP)), 0};
rows(end+1, :) = {'B1 no lateral stop at the 0.5 m dock (no errors)', 0, sum(LB{1}.E.lamp == LP.LAT_STOP), 0};

%% C. Realistic sensors: typical and worst run x 10 LiDAR timing phases
caseC = {'typical 20 ft 1.5/5', deg2rad(1.5), deg2rad(5), L20;
         'worst 40 ft 3/10',    p.veh.yaw_max, p.veh.articulation_max, L40};
nph = p.sim.lid_every;
SC = [];          % one row per run: [case, phase, max latency, false, missed, grey,
                  %   false strict, missed strict, degraded steps, chatter, lat stop shown,
                  %   true lat gap at first lat stop]
tic;
for c = 1:2
    for ph = 0:nph - 1
        run = s5b_make_run(p1, caseC{c, 2}, caseC{c, 3}, caseC{c, 4}, ph);
        rng(seed + 100 * c + ph, 'twister');
        run.sr = sensor_realisation(p1, 'random');
        out = simulate_run(p1, run);
        E = monitor_replay(out, p1);
        sc = s5b_score_lamp(out, E, p1);
        k_ls = find(E.lamp == LP.LAT_STOP, 1);
        g_ls = NaN;  if ~isempty(k_ls), g_ls = out.log.lat_gap(k_ls); end
        SC(end+1, :) = [c, ph, sc.max_lat, sc.false, sc.missed, sc.grey, sc.false_strict, ...
                        sc.missed_strict, sum(E.lamp == LP.DEGRADED), sc.chatter, ...
                        ~isempty(k_ls), g_ls];                                  %#ok<AGROW>
        if c == 2 && ph == 0, EC = E;  outC = out; end
    end
end
tC = toc;
rows(end+1, :) = {'C  max latency <= 0.5 s (R1/R2), all runs', 1, yes(max(SC(:, 3)) <= p.lat.warning_max), 0};
rows(end+1, :) = {'C  false warnings (grey-zone rule)', 0, sum(SC(:, 4) > 0), 0};
rows(end+1, :) = {'C  missed warnings (grey-zone rule)', 0, sum(SC(:, 5) > 0), 0};
rows(end+1, :) = {'C  degraded in healthy runs', 0, sum(SC(:, 9) > 0), 0};

%% D. Repeatability
E2 = monitor_replay(outC, p1);
rows(end+1, :) = {'D  replay gives an identical lamp', 1, yes(isequal(E2.lamp, EC.lamp)), 0};

%% Print
fprintf('\nStep 5b warning logic   (%s)\n', p.version);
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

fprintf('\nB  error-free sensors: latency from the TRUE crossing (ms)\n');
fprintf('   %-30s %8s %8s %9s %9s %8s\n', 'run / warning', 'cross t', 'lamp t', 'from true', 'from meas', 'Table13');
for c = 1:2
    W = LB{c}.W;
    for j = 1:size(W, 1)
        if isnan(W(j, 2)), continue; end
        fprintf('   %-30s %8.2f %8.2f %9.0f %9.0f %8.0f\n', sprintf('B%d %s', c, W_names{j}), ...
                W(j, 1), LB{c}.out.log.t(W(j, 4)), 1000 * W(j, 5), 1000 * W(j, 7), 1000 * W(j, 6));
    end
end
fprintf('   "from meas": from the moment the scan SAMPLED the gap below the threshold\n');
fprintf('   (Table 13 covers this: scan age <= 75 ms + 2nd scan 100 + 50 + lamp 20).\n');
fprintf('   "from true" adds the wait until the beam next passes that point (0-100 ms)\n');
fprintf('   and any estimate offset (corner reads ~2 cm high, S4e). It can exceed\n');
fprintf('   Table 13 (up to ~345 ms with no error) but must stay <= 0.5 s (R1/R2).\n');
fprintf('   Ranger path (each ranger vs the true gap at its own x): %d crossings,\n', size(lat_rng, 1));
fprintf('   latency %.0f-%.0f ms (Table 13: 80 ms).\n', 1000 * min(lat_rng(:, 1)), 1000 * max(lat_rng(:, 1)));

fprintf('\nC  realistic sensors: %d runs (%.0f s)\n', size(SC, 1), tC);
fprintf('   %-22s %9s %6s %6s %6s %8s %8s %8s %9s\n', 'case', 'max lat', 'false', 'missed', ...
        'grey', 'false-st', 'miss-st', 'chatter', 'lat stop');
for c = 1:2
    M = SC(SC(:, 1) == c, :);
    fprintf('   %-22s %7.0fms %6d %6d %6d %8d %8d %8d %6d/%d\n', caseC{c, 1}, 1000 * max(M(:, 3)), ...
            sum(M(:, 4) > 0), sum(M(:, 5) > 0), sum(M(:, 6) > 0), sum(M(:, 7) > 0), ...
            sum(M(:, 8) > 0), sum(M(:, 10)), sum(M(:, 11)), size(M, 1));
end
fprintf('   Counts are runs with at least one event (chatter: total events).\n');
fprintf('   "-st" = strict scoring (grey-zone events counted as failures, Guide §6).\n');
g = SC(SC(:, 11) == 1, 12);
if isempty(g)
    fprintf('   Lateral stop near the dock: never shown.\n');
else
    fprintf('   Lateral stop near the dock shown in %d runs; true lateral gap then %.3f-%.3f m\n', ...
            numel(g), min(g), max(g));
    fprintf('   (grey zone 0.50-0.65 m = pass under the Guide §6 rule; D9).\n');
end

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);
codes = [LP.OFF, LP.CLEAR, LP.LAT_CAUTION, LP.REAR_CAUTION, LP.DEGRADED, LP.LAT_STOP, LP.REAR_STOP];
labs  = {'off', 'clear', 'lat caution', 'rear caution', 'degraded', 'lat stop', 'rear stop'};
lvl = @(L) arrayfun(@(v) find(codes == v), L);
for c = 1:2
    lg = LB{c}.out.log;  E = LB{c}.E;
    subplot(2, 2, c);
    plot(lg.t, lg.rear_gap, 'r-', lg.t, lg.lat_gap, 'b-');  hold on;
    plot(lg.t([1 end]), p.thr.rear_caution * [1 1], 'r:', lg.t([1 end]), p.thr.rear_stop * [1 1], 'r--');
    plot(lg.t([1 end]), p.thr.lat_caution * [1 1], 'b:', lg.t([1 end]), p.thr.lat_stop * [1 1], 'b--');
    hold off;  grid on;  box on;  ylim([0 6]);  xlabel('t (s)');  ylabel('true gap (m)');
    legend({'rear', 'lateral'}, 'Location', 'northeast');
    title(sprintf('B%d %s', c, caseB{c, 1}));
    subplot(2, 2, c + 2);
    stairs(E.t, lvl(E.lamp), 'k-', 'LineWidth', 1.2);
    set(gca, 'YTick', 1:numel(codes), 'YTickLabel', labs);  ylim([0.5 numel(codes) + 0.5]);
    grid on;  box on;  xlabel('t (s)');  title('lamp state (error-free sensors)');
end
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S5b_warning_logic.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 5b check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
