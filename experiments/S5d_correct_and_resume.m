% S5d_correct_and_resume  Step 5d check: stop, straighten, resume (D16).
%   Closed loop as in 5c, with p.drv.lat_stop_rule = 'correct': on the first
%   lateral stop (red steady) the driver stops, the heading is straightened
%   at rest about the near rear corner (psi = gamma = 0, A35), and after
%   1.2 s (A36) the truck reverses on at crawl (speed-up 5 m/s^2, A37) under
%   the steady red (A34). Only rear stop (red 2 Hz) or degraded ends the run.
%   The start y0 is given or drawn (A38), not back-solved; the docked gap is
%   an outcome. Lamp priority D17 (degraded above lateral stop) is checked in
%   S5b.
%   Parts:
%     A  hand tests: lamp sequences -> driver events; speed-up after resume
%     B  error-free sensors, typical and worst truck, start 1.2 m: one
%        correction; gap unchanged by the straightening; docked gap = hand;
%        final rear gap = hand and inside CA2 §6.2; overhang <= 0.20 m
%     C  start invariance: same truck, starts 0.9 / 1.2 / 1.4 m -> same
%        docked gap (within 1 cm)
%     D  straight truck f = 0 at y0 = 0.5 m, realistic sensors (the 5c part
%        D case): now docks at the platform
%     E  start above the upper limit: no lateral stop, docks off-target
%        (overhang > 0.20 m, drift = hand); start AT the limit: dock accepted
%     F  start inside the stop zone (0.45 m) at the approach speed: no
%        contact; docked gap = hand
%     G  realistic sensors, 10 typical + 10 worst runs, y0 drawn uniform from
%        start_y0_range (A38): no contact, zero false / missed (grey-zone
%        rule), true gap at each stop within R3 (15 cm), overhang <= 0.20 m,
%        no degraded. Latency from the true crossing is reported (R2 timing,
%        from the measured crossing, is checked in B)
%   Helper: analysis/s5d_run. Output: printed tables, results/S5d_correct_and_resume.png.
%   Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
assert(strcmp(p.drv.lat_stop_rule, 'correct'), 'S5d needs p.drv.lat_stop_rule = ''correct'' (D16).');
seed = p.runs.seed_base;
L20 = p.veh.container_len_20ft;  L40 = p.veh.container_len_40ft;
dt = p.sim.dt;  LP = p.lamp;  v_c = p.drv.crawl_speed;
rows = {};
yes = @(c) double(logical(c));
W_names = {'lat caution', 'rear caution', 'lat stop', 'rear stop'};
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;
d_resp = @(v) v * p.drv.lamp_response + v^2 / (2 * p.drv.decel);   % distance after the lamp (D11)
ev_k = @(out, ty) round([out.event_log(strcmp({out.event_log.type}, ty)).t] / dt) + 1;

%% A. Hand tests
seqs = {'caution, lat stop, clear, lat stop again, rear stop', ...
            [LP.CLEAR LP.LAT_CAUTION LP.LAT_STOP LP.CLEAR LP.LAT_STOP LP.REAR_STOP], ...
            {'', 'caution', 'lat_stop', '', '', 'stop'};
        'lat stop, then degraded (D12)', [LP.LAT_STOP LP.DEGRADED LP.LAT_STOP], {'lat_stop', 'stop', ''};
        'rear stop first: lat stop after it ignored', [LP.REAR_CAUTION LP.REAR_STOP LP.LAT_STOP], ...
            {'caution', 'stop', ''}};
for i = 1:size(seqs, 1)
    lf = false(1, 3);  got = cell(1, numel(seqs{i, 2}));
    for j = 1:numel(seqs{i, 2}), [got{j}, lf] = lamp_to_event(seqs{i, 2}(j), lf, p); end
    rows(end+1, :) = {['A  ' seqs{i, 1}], 1, yes(isequal(got, seqs{i, 3})), 0};   %#ok<AGROW>
end
ph = p;  ph.drv.lat_stop_rule = 'halt';  lf = false(1, 3);  got = cell(1, 2);
seqH = [LP.LAT_STOP LP.REAR_STOP];
for j = 1:2, [got{j}, lf] = lamp_to_event(seqH(j), lf, ph); end
rows(end+1, :) = {'A  ''halt'' rule (5c): lat stop -> stop, run over', 1, yes(isequal(got, {'stop', ''})), 0};
% Resume from rest: speed-up at 5 m/s^2 (A37) -> crawl after 6 steps;
% distance in those 6 steps = v^2/(2a) + v (0.06 - v/a).
drv = driver_model('init', p, 0, p.drv.lamp_allowance);  drv.v_cmd = 0;
v = NaN(10, 1);  s = 0;
for k = 1:10
    ev = '';  if k == 1, ev = 'resume'; end
    [drv, ds] = driver_model('step', p, drv, ev);  v(k) = drv.v;
    if k <= 6, s = s + ds; end
end
ta = v_c / p.drv.accel;
rows(end+1, :) = {'A  resume: first step at crawl = 6', 6, find(abs(v - v_c) < 1e-12, 1), 0};
rows(end+1, :) = {'A  resume: distance in 6 steps (hand) [m]', v_c^2 / (2 * p.drv.accel) + v_c * (6 * dt - ta), s, 1e-12};

%% B. Error-free sensors, closed loop, start 1.2 m
caseB = {'typical 20 ft 1.5/5', deg2rad(1.5), deg2rad(5), L20;
         'worst 40 ft 3/10',    p.veh.yaw_max, p.veh.articulation_max, L40};
y0B = 1.2;
RB = cell(2, 1);
tic;
for c = 1:2
    run = s5d_run(p1, caseB{c, 2}, caseB{c, 3}, caseB{c, 4}, 0, y0B);
    run.sr = sensor_realisation(p1, 'nominal');
    out = simulate_run(p1, run);
    lg = out.log;  E = monitor_replay(out, p1);  nm = sprintf('B%d ', c);
    f0 = out.f0;
    rows(end+1, :) = {[nm 'ends stopped (final stop), no contact'], 1, yes(strcmp(out.reason, 'stopped') && ~out.contact), 0};
    rows(end+1, :) = {[nm 'one correction'], 1, out.n_corr, 0};
    kc = find(lg.corr == 2, 1);
    % The turn happens at the end of the last braking step: the corner y moves
    % only by that step's drift, not by the turn (A35).
    rows(end+1, :) = {[nm 'straightening leaves the gap unchanged [m]'], ...
                      lg.y(kc - 1) - f0 * (lg.x(kc - 1) - lg.x(kc)), lg.y(kc), 1e-12};
    kr = ev_k(out, 'resume');
    % A35: psi and gamma ramp linearly to 0 over the 1.2 s pause (A36), so
    % each 10 ms step turns by 1/120 of the heading at standstill.
    % Row kr is the pose at the START of the resume step; the last ramp step
    % (psi = 0) is applied in that step before the truck moves, so the logged
    % pose is straight from row kr + 1, the first row after any motion.
    rows(end+1, :) = {[nm 'psi, gamma = 0 once moving again'], 0, max(abs([lg.psi(kr+1:end); lg.gamma(kr+1:end)])), 0};
    rows(end+1, :) = {[nm 'yaw step during the pause = psi/120 [deg]'], rad2deg(lg.psi(kc)) / round(p.drv.resume_delay / dt), ...
                      rad2deg(max(abs(diff(lg.psi(kc:kr+1))))), 1e-9};
    rows(end+1, :) = {[nm 'lateral gap constant after it [m]'], 0, max(lg.lat_gap(kc:end)) - min(lg.lat_gap(kc:end)), 1e-12};
    kl = ev_k(out, 'lat_stop');  vl = lg.v(kl);
    rows(end+1, :) = {[nm 'speed at the lateral stop <= crawl (R1.2)'], 1, yes(vl <= v_c + 1e-9), 0};
    hand_lat = lg.lat_gap(kl) - f0 * d_resp(vl);
    rows(end+1, :) = {[nm 'docked gap (hand) [m]'], hand_lat, lg.lat_gap(end), 1e-3};
    rows(end+1, :) = {[nm 'docked gap >= CA2 Table 10 worst (0.5-0.15-f 0.647)'], 1, ...
                      yes(lg.lat_gap(end) >= p.thr.lat_stop - p.req.R3_tol - f0 * p.val.stop_dist(1)), 0};
    rows(end+1, :) = {[nm 'true gap at the lateral stop within R3 15 cm'], 1, ...
                      yes(p.thr.lat_stop - lg.lat_gap(kl) <= p.req.R3_tol), 0};
    rows(end+1, :) = {[nm 'resume 1.2 s after standstill (A36) [s]'], p.drv.resume_delay, lg.t(kr) - lg.t(kc), dt + 1e-9};
    ks = ev_k(out, 'stop');  vs = lg.v(ks);
    rows(end+1, :) = {[nm 'final stop is the rear stop'], LP.REAR_STOP, lg.lamp(ks), 0};
    rows(end+1, :) = {[nm 'speed at the rear stop = crawl'], v_c, vs, 1e-9};
    hand_rear = lg.rear_gap(ks) - d_resp(vs);              % psi = 0: x moves 1:1 with the path
    rows(end+1, :) = {[nm 'final rear gap (hand) [m]'], hand_rear, lg.rear_gap(end), 1e-3};
    rows(end+1, :) = {[nm 'final rear gap in CA2 §6.2 0.20-0.50 m'], 1, yes(lg.rear_gap(end) >= 0.20 && lg.rear_gap(end) <= 0.50), 0};
    rows(end+1, :) = {[nm 'dock acceptable, overhang <= 0.20 m'], 1, yes(out.aligned), 0};
    rows(end+1, :) = {[nm 'replay lamp = closed-loop lamp'], 1, yes(isequaln(E.lamp, lg.lamp)), 0};
    % R1/R2 timing is from the MEASURED crossing (CA2 R2 "when the measured
    % gap falls below"): lamp step = hand step from the estimates, and
    % measured-to-lamp <= the Table 13 path. The latency from the TRUE
    % crossing is reported: at crawl the lateral gap closes only f x 0.28 m/s,
    % so the ~1-2 cm high corner reading (S4e) adds 0.3-0.6 s.
    W = s5b_warn_table(out, E, p1);
    for j = 1:4
        if isnan(W(j, 2)) || W(j, 4) < W(j, 3), continue; end      % none, or covered by an earlier stop
        rows(end+1, :) = {sprintf('%s%s: lamp step = hand step', nm, W_names{j}), W(j, 3), W(j, 4), 0};
        if ~isnan(W(j, 7))
            rows(end+1, :) = {sprintf('%s%s: measured-to-lamp <= 270 ms', nm, W_names{j}), 1, ...
                              yes(W(j, 7) <= W(j, 6) + 1e-9), 0};
        end
    end
    RB{c} = struct('out', out, 'W', W, 'kc', kc, 'hand_lat', hand_lat, 'hand_rear', hand_rear);
end
tB = toc;

%% C. Start invariance (typical truck)
y0C = [0.9, 1.2, 1.4];  gC = NaN(size(y0C));  xC = NaN(size(y0C));
for i = 1:numel(y0C)
    if y0C(i) == y0B
        out = RB{1}.out;
    else
        run = s5d_run(p1, caseB{1, 2}, caseB{1, 3}, L20, 0, y0C(i));
        run.sr = sensor_realisation(p1, 'nominal');
        out = simulate_run(p1, run);
    end
    gC(i) = out.lat_gap_end;
    k2 = find(out.log.corr == 2, 1);  xC(i) = out.log.x(k2);
end
rows(end+1, :) = {'C  docked gaps inside 0.5-0.15-f 0.647 .. 0.5 (all)', 1, ...
                  yes(all(gC >= p.thr.lat_stop - p.req.R3_tol - RB{1}.out.f0 * p.val.stop_dist(1) & gC <= p.thr.lat_stop)), 0};

%% D. Straight truck f = 0 at y0 = 0.5 m, realistic sensors (5c part D case)
SD = [];
for i = 1:3
    run = s5d_run(p1, 0, 0, L20, 0, p.thr.lat_stop);
    rng(seed + 500 + i, 'twister');
    run.sr = sensor_realisation(p1, 'random');
    out = simulate_run(p1, run);  lg = out.log;
    kl = ev_k(out, 'lat_stop');  xl = NaN;  if ~isempty(kl), xl = lg.x(kl); end
    SD(end+1, :) = [out.contact, strcmp(out.reason, 'stopped'), lg.rear_gap(end), lg.lat_gap(end), ...
                    out.n_corr, xl, lg.t(end), out.aligned];                          %#ok<AGROW>
end
rows(end+1, :) = {'D  f = 0: contact (runs)', 0, sum(SD(:, 1)), 0};
rows(end+1, :) = {'D  f = 0: every run reaches the rear stop', 1, yes(all(SD(:, 2))), 0};
rows(end+1, :) = {'D  f = 0: final rear gap in 0.20-0.50 m (all)', 1, yes(all(SD(:, 3) >= 0.20 & SD(:, 3) <= 0.50)), 0};
rows(end+1, :) = {'D  f = 0: dock acceptable (all)', 1, yes(all(SD(:, 8))), 0};

%% E. Upper start limit
runE = s5d_run(p1, caseB{1, 2}, caseB{1, 3}, L20, 0, 0);
[loE, hiE] = start_y0_range(p, runE);
SE = cell(2, 1);
for i = 1:2
    runE.y0 = hiE + 0.10 * (i == 1);
    runE.sr = sensor_realisation(p1, 'nominal');
    SE{i} = simulate_run(p1, runE);
end
o = SE{1};  lg = o.log;
rows(end+1, :) = {'E  start 0.10 m above the limit: no lateral stop', 0, o.n_corr + numel(ev_k(o, 'lat_stop')), 0};
rows(end+1, :) = {'E  ... ends stopped, no contact', 1, yes(strcmp(o.reason, 'stopped') && ~o.contact), 0};
rows(end+1, :) = {'E  ... docked gap = y0 - f (x0 - x_end) [m]', lg.y(1) - o.f0 * (lg.x(1) - lg.x(end)), lg.lat_gap(end), 1e-9};
rows(end+1, :) = {'E  ... off-target dock (overhang > 0.20 m)', 1, yes(o.off_target && o.overhang > p.dock.overhang_max), 0};
o = SE{2};
rows(end+1, :) = {'E  start at the limit: dock acceptable', 1, yes(o.aligned && ~o.contact), 0};

%% F. Start inside the stop zone, approach speed
runF = s5d_run(p1, caseB{1, 2}, caseB{1, 3}, L20, 0, 0.45);
runF.sr = sensor_realisation(p1, 'nominal');
oF = simulate_run(p1, runF);  lg = oF.log;
klF = ev_k(oF, 'lat_stop');  vlF = lg.v(klF);
handF = lg.lat_gap(klF) - oF.f0 * d_resp(vlF);
rows(end+1, :) = {'F  start 0.45 m: lateral stop at approach speed', p.drv.approach_speed, vlF, 1e-9};
rows(end+1, :) = {'F  ... docked gap (hand) [m]', handF, lg.lat_gap(end), 1e-3};
rows(end+1, :) = {'F  ... no contact (min lateral gap > 0)', 1, yes(min(lg.lat_gap) > 0 && ~oF.contact), 0};
rows(end+1, :) = {'F  ... reaches the rear stop, final rear 0.20-0.50 m', 1, ...
                  yes(strcmp(oF.reason, 'stopped') && lg.rear_gap(end) >= 0.20 && lg.rear_gap(end) <= 0.50), 0};

%% G. Realistic sensors, drawn starts (A38)
nG = 10;  SG = [];   % [case, y0, contact, stopped, max lat, false, missed, grey, false-st,
                     %  missed-st, corrections, docked lat, final rear, overhang, aligned, run t, degraded]
tic;
for c = 1:2
    for i = 1:nG
        rng(seed + 700 + 100 * c + i, 'twister');
        run = s5d_run(p1, caseB{c, 2}, caseB{c, 3}, caseB{c, 4}, randi(p.sim.lid_every) - 1, 0);
        [lo, hi] = start_y0_range(p, run);
        run.y0 = lo + (hi - lo) * rand();
        run.sr = sensor_realisation(p1, 'random');
        out = simulate_run(p1, run);  lg = out.log;
        sc = s5b_score_lamp(out, struct('lamp', lg.lamp), p1);
        kl = ev_k(out, 'lat_stop');  ov_lat = NaN;  if ~isempty(kl), ov_lat = p.thr.lat_stop - lg.lat_gap(kl); end
        ks = ev_k(out, 'stop');      ov_rear = p.thr.rear_stop - lg.rear_gap(ks);
        SG(end+1, :) = [c, run.y0, out.contact, strcmp(out.reason, 'stopped'), sc.max_lat, sc.false, ...
                        sc.missed, sc.grey, sc.false_strict, sc.missed_strict, out.n_corr, ...
                        lg.lat_gap(end), lg.rear_gap(end), out.overhang, out.aligned, lg.t(end), ...
                        sum(lg.lamp == LP.DEGRADED), ov_lat, ov_rear];                 %#ok<AGROW>
    end
end
tG = toc;
rows(end+1, :) = {'G  contact (runs)', 0, sum(SG(:, 3)), 0};
rows(end+1, :) = {'G  every run reaches the final stop', 1, yes(all(SG(:, 4))), 0};
rows(end+1, :) = {'G  true gap at the lateral stop within R3 15 cm', 1, yes(all(SG(~isnan(SG(:, 18)), 18) <= p.req.R3_tol)), 0};
rows(end+1, :) = {'G  true gap at the rear stop within R3 15 cm', 1, yes(all(SG(:, 19) <= p.req.R3_tol)), 0};
rows(end+1, :) = {'G  false warnings (grey-zone rule, runs)', 0, sum(SG(:, 6) > 0), 0};
rows(end+1, :) = {'G  missed warnings (grey-zone rule, runs)', 0, sum(SG(:, 7) > 0), 0};
rows(end+1, :) = {'G  dock acceptable, overhang <= 0.20 m (all)', 1, yes(all(SG(:, 15))), 0};
rows(end+1, :) = {'G  final rear gap in CA2 §6.2 0.20-0.50 m (all)', 1, yes(all(SG(:, 13) >= 0.20 & SG(:, 13) <= 0.50)), 0};
rows(end+1, :) = {'G  degraded in healthy runs (incl. heading jump)', 0, sum(SG(:, 17) > 0), 0};

%% Print
fprintf('\nStep 5d stop, straighten, resume   (%s)\n', p.version);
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

fprintf('\nB  error-free sensors, start y0 = %.2f m (%.0f s)\n', y0B, tB);
for c = 1:2
    r = RB{c};  o = r.out;  lg = o.log;
    fprintf('   %s: f = %.4f, run %.1f s, docked lateral %.4f m (hand %.4f), final rear %.3f m (hand %.3f), overhang %.3f m\n', ...
            caseB{c, 1}, o.f0, lg.t(end), lg.lat_gap(end), r.hand_lat, lg.rear_gap(end), r.hand_rear, o.overhang);
    for j = 1:4
        if isnan(r.W(j, 2)), continue; end
        fprintf('      %-12s latency from true %4.0f ms, from measured %4.0f ms\n', W_names{j}, ...
                1000 * r.W(j, 5), 1000 * r.W(j, 7));
    end
    for e = o.event_log
        k = round(e.t / dt) + 1;
        fprintf('      %-8s t = %6.2f s, x = %6.2f m, rear %.3f m, lateral %.4f m, speed %.3f m/s\n', ...
                e.type, e.t, e.x, e.rear_gap, lg.lat_gap(k), lg.v(k));
    end
    fprintf('      straightened at t = %.2f s, x = %.2f m (psi %.1f -> 0 deg, gamma %.1f -> 0 deg)\n', ...
            o.corr.t, o.corr.x, rad2deg(o.corr.psi_before), rad2deg(o.corr.gamma_before));
end

fprintf('\nC  start invariance, typical truck\n');
for i = 1:numel(y0C)
    fprintf('   start %.2f m: straightened at x = %5.2f m, docked lateral %.4f m\n', y0C(i), xC(i), gC(i));
end

fprintf('\nD  straight truck f = 0, start 0.5 m, realistic sensors\n');
for i = 1:size(SD, 1)
    fprintf('   run %d: lateral stop at x = %6.2f m, corrections %d, final rear %.3f m, lateral %.3f m, after %.1f s\n', ...
            i, SD(i, 6), SD(i, 5), SD(i, 3), SD(i, 4), SD(i, 7));
end
fprintf('   (5c, halt rule: stopped about 10.5 m short of the platform)\n');

fprintf('\nE  start range, typical truck: %.3f - %.3f m (start_y0_range)\n', loE, hiE);
for i = 1:2
    o = SE{i};
    fprintf('   start %.3f m: corrections %d, docked lateral %.4f m, overhang %.3f m, acceptable %d\n', ...
            o.log.y(1), o.n_corr, o.lat_gap_end, o.overhang, o.aligned);
end

fprintf('\nF  start 0.45 m (inside the stop zone): lateral stop at t = %.2f s, docked lateral %.4f m (hand %.4f), min lateral %.4f m, final rear %.3f m\n', ...
        oF.log.t(klF), oF.lat_gap_end, handF, min(oF.log.lat_gap), oF.log.rear_gap(end));

fprintf('\nG  realistic sensors, drawn starts: %d runs (%.0f s)\n', size(SG, 1), tG);
fprintf('   %-20s %11s %8s %5s %5s %5s %7s %7s %5s %15s %13s %13s %11s\n', 'case', 'start m', 'max lat', 'false', ...
        'miss', 'grey', 'fls-st', 'mis-st', 'corr', 'docked lat m', 'final rear m', 'overhang m', 'run t s');
for c = 1:2
    M = SG(SG(:, 1) == c, :);
    fprintf('   %-20s %.2f-%.2f %6.0fms %5d %5d %5d %7d %7d %2d/%d  %.3f-%.3f  %.3f-%.3f  %.3f-%.3f  %4.1f-%4.1f\n', ...
            caseB{c, 1}, min(M(:, 2)), max(M(:, 2)), 1000 * max(M(:, 5)), sum(M(:, 6) > 0), sum(M(:, 7) > 0), ...
            sum(M(:, 8) > 0), sum(M(:, 9) > 0), sum(M(:, 10) > 0), sum(M(:, 11)), size(M, 1), ...
            min(M(:, 12)), max(M(:, 12)), min(M(:, 13)), max(M(:, 13)), min(M(:, 14)), max(M(:, 14)), ...
            min(M(:, 16)), max(M(:, 16)));
end
fprintf('   CA2 §6.2 expects the truck to stop 0.20-0.50 m from the platform; overhang limit 0.20 m (D9).\n');
fprintf('   max lat = latency from the TRUE crossing (reported; R2 timing is from the measured crossing, part B).\n');
fprintf('   true gap below the line when the stop first shows: lateral up to %.1f cm, rear up to %.1f cm (R3: 15 cm)\n', ...
        100 * max(SG(:, 18)), 100 * max(SG(:, 19)));
[~, iw] = min(SG(:, 12));
fprintf('   smallest docked lateral %.3f m: start %.3f m (case %d) -- lateral stop reached before the truck was at crawl\n', ...
        SG(iw, 12), SG(iw, 2), SG(iw, 1));

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 900]);
codes = [LP.OFF, LP.CLEAR, LP.LAT_CAUTION, LP.REAR_CAUTION, LP.DEGRADED, LP.LAT_STOP, LP.REAR_STOP];
labs  = {'off', 'clear', 'lat caution', 'rear caution', 'degraded', 'lat stop', 'rear stop'};
lvl = @(L) arrayfun(@(v) find(codes == v), L);
for c = 1:2
    lg = RB{c}.out.log;
    subplot(4, 2, c);
    plot(lg.t, lg.rear_gap, 'r-', lg.t, lg.lat_gap, 'b-');  hold on;
    plot(lg.t([1 end]), p.thr.rear_stop * [1 1], 'r--', lg.t([1 end]), p.thr.lat_stop * [1 1], 'b--');
    hold off;  grid on;  box on;  ylim([0 6]);  ylabel('true gap (m)');
    legend({'rear', 'lateral'}, 'Location', 'northeast');
    title(sprintf('B%d %s, start %.1f m', c, caseB{c, 1}, y0B));
    subplot(4, 2, c + 2);
    stairs(lg.t, lvl(lg.lamp), 'k-', 'LineWidth', 1.2);
    set(gca, 'YTick', 1:numel(codes), 'YTickLabel', labs);  ylim([0.5 numel(codes) + 0.5]);
    grid on;  box on;  title('lamp state');
    subplot(4, 2, c + 4);
    plot(lg.t, 3.6 * lg.v, 'k-', 'LineWidth', 1.2);
    grid on;  box on;  ylim([0 4.5]);  ylabel('speed (km/h)');
    title('driver speed: stop, straighten, resume at crawl');
    subplot(4, 2, c + 6);
    plot(lg.t, rad2deg(lg.psi), 'k-', lg.t, rad2deg(lg.gamma), 'k--', 'LineWidth', 1.2);
    grid on;  box on;  xlabel('t (s)');  ylabel('angle (deg)');
    legend({'yaw \psi', 'articulation \gamma'}, 'Location', 'northeast');
    title('heading straightened at standstill over the 1.2 s pause (A35)');
end
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S5d_correct_and_resume.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 5d check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
