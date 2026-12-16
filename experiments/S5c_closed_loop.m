% S5c_closed_loop  Build step 5c: the lamp drives the driver (closed loop).
%   Each 10 ms step: sensors -> monitor_step (sees sensor readings only) ->
%   lamp -> lamp_to_event -> driver_model -> truck. Rules:
%     first caution -> crawl (R1.2); first stop or degraded -> stop (R2, D12);
%     reaction 1.2 s + brake lag 0.6 s after the lamp, no 0.5 s allowance (D11);
%     the driver never speeds up again; dark lamp at start: keep going (D15);
%     start y back-solved on the error-free closed-loop run (D13).
%   Checks:
%     A  hand tests: lamp sequences -> driver events (lamp_to_event); the
%        driver acts exactly 180 steps (1.8 s) after the lamp
%     B  error-free sensors, typical and worst run: back-solve converges;
%        stops, no contact; final lateral gap = 0.5 m (D9); crawl when the
%        stop shows (R1.2); final rear gap = hand number; replaying the
%        closed-loop log gives the identical lamp (the monitor saw only
%        sensor data); latency as in S5b
%     C  realistic sensors, typical and worst run x 10 LiDAR phases: no
%        contact; zero false / missed warnings (grey-zone rule, Guide §6);
%        latency <= 0.5 s; crawl at the stop. Reported: final gaps, run time,
%        grey-zone and strict counts, chatter, stops caused by a lateral stop
%     D  observation only (no pass/fail): straight approach, f = 0 (D9
%        heads-up): where the lamp and the truck stop
%   Helper: analysis/s5c_run (closed-loop run struct).
%   Output: printed tables, results/S5c_closed_loop.png. Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p.drv.lat_stop_rule = 'halt';   % 5c behaviour: a lateral stop ends the run (S5d tests D16)
seed = p.runs.seed_base;
L20 = p.veh.container_len_20ft;  L40 = p.veh.container_len_40ft;
dt = p.sim.dt;  LP = p.lamp;
rows = {};
yes = @(c) double(logical(c));
W_names = {'lat caution', 'rear caution', 'lat stop', 'rear stop'};
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;

%% A. Hand tests: lamp -> driver
seqs = {'clear, lat caution, clear, rear caution, rear stop', ...
            [LP.OFF LP.CLEAR LP.LAT_CAUTION LP.CLEAR LP.REAR_CAUTION LP.REAR_STOP], {'', '', 'caution', '', '', 'stop'};
        'clear, degraded (D12)', [LP.CLEAR LP.DEGRADED LP.CLEAR], {'', 'stop', ''};
        'lat stop first, then rear caution', [LP.LAT_STOP LP.REAR_CAUTION LP.REAR_STOP], {'stop', '', ''};
        'dark lamp only (D15)', [LP.OFF LP.OFF], {'', ''}};
for i = 1:size(seqs, 1)
    lf = [false false];  got = cell(1, numel(seqs{i, 2}));
    for j = 1:numel(seqs{i, 2}), [got{j}, lf] = lamp_to_event(seqs{i, 2}(j), lf, p); end
    rows(end+1, :) = {['A  ' seqs{i, 1}], 1, yes(isequal(got, seqs{i, 3})), 0};   %#ok<AGROW>
end
% Driver: caution at step 1 -> speed first falls at step 181 (1.8 s, D11).
nA = 400;  v = NaN(nA, 1);
drv = driver_model('init', p, p.drv.approach_speed, p.drv.lamp_allowance);
for k = 1:nA
    ev = '';  if k == 1, ev = 'caution'; end
    [drv, ~] = driver_model('step', p, drv, ev);  v(k) = drv.v;
end
rows(end+1, :) = {'A  caution: first slower step = 181 (1.8 s)', 181, find(v < p.drv.approach_speed, 1), 0};
rows(end+1, :) = {'A  caution: settles at crawl 0.278 m/s', p.drv.crawl_speed, v(end), 1e-12};
drv = driver_model('init', p, p.drv.crawl_speed, p.drv.lamp_allowance);
for k = 1:nA
    ev = '';  if k == 1, ev = 'stop'; end
    [drv, ~] = driver_model('step', p, drv, ev);  v(k) = drv.v;
end
rows(end+1, :) = {'A  stop: first slower step = 181 (1.8 s)', 181, find(v < p.drv.crawl_speed, 1), 0};
rows(end+1, :) = {'A  stop: standstill', 0, v(end), 1e-12};

%% B. Error-free sensors, closed loop
caseB = {'typical 20 ft 1.5/5', deg2rad(1.5), deg2rad(5), L20;
         'worst 40 ft 3/10',    p.veh.yaw_max, p.veh.articulation_max, L40};
RB = cell(2, 1);  y0B = NaN(2, 1);
tic;
for c = 1:2
    run = s5c_run(p, caseB{c, 2}, caseB{c, 3}, caseB{c, 4}, 0);
    [run, info] = align_start_y0(p1, run);
    y0B(c) = run.y0;
    run.sr = sensor_realisation(p1, 'nominal');
    out = simulate_run(p1, run);
    lg = out.log;  E = monitor_replay(out, p1);
    nm = sprintf('B%d ', c);
    rows(end+1, :) = {[nm 'back-solve converged (|err| < 1 mm)'], 1, yes(abs(info.err) < 1e-3), 0};
    rows(end+1, :) = {[nm 'ends stopped, no contact'], 1, yes(strcmp(out.reason, 'stopped') && ~out.contact), 0};
    rows(end+1, :) = {[nm 'final lateral gap (D9) [m]'], p.dock.lat_gap_target, lg.lat_gap(end), 1e-3};
    rows(end+1, :) = {[nm 'dock acceptable, overhang <= 0.20 m'], 1, yes(out.aligned), 0};
    rows(end+1, :) = {[nm 'replay lamp = closed-loop lamp'], 1, yes(isequaln(E.lamp, lg.lamp)), 0};
    % Stop event: the driver keeps v for 1.8 s, then brakes at 5 m/s^2 (D11).
    es = out.event_log(strcmp({out.event_log.type}, 'stop'));
    ks = round(es.t / dt) + 1;  vs = lg.v(ks);
    rows(end+1, :) = {[nm 'speed when the stop shows <= crawl (R1.2)'], 1, yes(vs <= p.drv.crawl_speed + 1e-9), 0};
    dxds = (lg.x(ks) - lg.x(ks + 1)) / (vs * dt);           % x moved per metre of path
    hand = lg.rear_gap(ks) - dxds * (vs * p.drv.lamp_response + vs^2 / (2 * p.drv.decel));
    rows(end+1, :) = {[nm 'final rear gap (hand) [m]'], hand, lg.rear_gap(end), 1e-3};
    W = s5b_warn_table(out, E, p1);
    for j = 1:4
        if isnan(W(j, 2)), continue; end
        rows(end+1, :) = {sprintf('%s%s: latency <= 0.5 s', nm, W_names{j}), 1, yes(W(j, 5) <= p.lat.warning_max), 0};
        if ~isnan(W(j, 7))
            rows(end+1, :) = {sprintf('%s%s: measured-to-lamp <= 270 ms', nm, W_names{j}), 1, ...
                              yes(W(j, 7) <= W(j, 6) + 1e-9), 0};
        end
    end
    RB{c} = struct('out', out, 'E', E, 'W', W, 'info', info, 'ks', ks, 'vs', vs, 'hand', hand);
end
rows(end+1, :) = {'B1 typical: lamp leaves dark as lateral caution (D14)', LP.LAT_CAUTION, ...
                  RB{1}.out.log.lamp(find(RB{1}.out.log.lamp ~= LP.OFF, 1)), 0};
tB = toc;

%% C. Realistic sensors, closed loop
nph = p.sim.lid_every;
SC = [];   % [case, phase, contact, stopped, max lat, false, missed, grey, false-st,
           %  missed-st, chatter, v at stop, final rear, final lat, run t, stop by lat stop,
           %  degraded steps]
tic;
for c = 1:2
    for ph = 0:nph - 1
        run = s5c_run(p, caseB{c, 2}, caseB{c, 3}, caseB{c, 4}, ph);
        run.y0 = y0B(c);                                   % same start as B (D13)
        rng(seed + 200 + 100 * c + ph, 'twister');
        run.sr = sensor_realisation(p1, 'random');
        out = simulate_run(p1, run);
        lg = out.log;
        sc = s5b_score_lamp(out, struct('lamp', lg.lamp), p1);
        es = out.event_log(strcmp({out.event_log.type}, 'stop'));
        vs = NaN;  by_lat = 0;
        if ~isempty(es)
            ks = round(es.t / dt) + 1;  vs = lg.v(ks);  by_lat = lg.lamp(ks) == LP.LAT_STOP;
        end
        SC(end+1, :) = [c, ph, out.contact, strcmp(out.reason, 'stopped'), sc.max_lat, sc.false, ...
                        sc.missed, sc.grey, sc.false_strict, sc.missed_strict, sc.chatter, vs, ...
                        lg.rear_gap(end), lg.lat_gap(end), lg.t(end), by_lat, ...
                        sum(lg.lamp == LP.DEGRADED)];                                   %#ok<AGROW>
    end
end
tC = toc;
rows(end+1, :) = {'C  contact (runs)', 0, sum(SC(:, 3)), 0};
rows(end+1, :) = {'C  every run ends stopped', 1, yes(all(SC(:, 4))), 0};
rows(end+1, :) = {'C  max latency <= 0.5 s (R1/R2)', 1, yes(max(SC(:, 5)) <= p.lat.warning_max), 0};
rows(end+1, :) = {'C  false warnings (grey-zone rule, runs)', 0, sum(SC(:, 6) > 0), 0};
rows(end+1, :) = {'C  missed warnings (grey-zone rule, runs)', 0, sum(SC(:, 7) > 0), 0};
rows(end+1, :) = {'C  speed when the stop shows <= crawl (R1.2)', 1, ...
                  yes(all(SC(:, 12) <= p.drv.crawl_speed + 1e-9)), 0};
rows(end+1, :) = {'C  degraded in healthy runs', 0, sum(SC(:, 17) > 0), 0};

%% D. Observation: straight approach, f = 0
SD = [];
for i = 1:3
    run = s5c_run(p, 0, 0, L20, 0);
    if i == 1, run = align_start_y0(p1, run);  y0D = run.y0;  else, run.y0 = y0D; end
    rng(seed + 500 + i, 'twister');
    run.sr = sensor_realisation(p1, 'random');
    out = simulate_run(p1, run);  lg = out.log;
    k_ls = find(lg.lamp == LP.LAT_STOP, 1);  x_ls = NaN;  if ~isempty(k_ls), x_ls = lg.x(k_ls); end
    SD(end+1, :) = [lg.lat_gap(end), x_ls, lg.x(end), lg.rear_gap(end), lg.t(end)];   %#ok<AGROW>
end

%% Print
fprintf('\nStep 5c closed loop   (%s)\n', p.version);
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

fprintf('\nB  error-free sensors, closed loop (%.0f s)\n', tB);
for c = 1:2
    r = RB{c};  lg = r.out.log;
    fprintf('   %s: y0 %.3f m (%d back-solve runs), run %.1f s, final rear %.3f m (hand %.3f),\n', ...
            caseB{c, 1}, y0B(c), r.info.passes, lg.t(end), lg.rear_gap(end), r.hand);
    fprintf('      final lateral %.4f m, overhang %.3f m\n', lg.lat_gap(end), r.out.overhang);
    for e = r.out.event_log
        fprintf('      driver %-7s at t = %6.2f s, rear %.3f m, lateral %.3f m\n', e.type, e.t, ...
                e.rear_gap, lg.lat_gap(round(e.t / dt) + 1));
    end
    for j = 1:4
        if isnan(r.W(j, 2)), continue; end
        fprintf('      %-12s latency from true %4.0f ms, from measured %4.0f ms\n', W_names{j}, ...
                1000 * r.W(j, 5), 1000 * r.W(j, 7));
    end
end

fprintf('\nC  realistic sensors, closed loop: %d runs (%.0f s)\n', size(SC, 1), tC);
fprintf('   %-20s %8s %5s %5s %5s %7s %7s %7s %13s %15s %9s %7s\n', 'case', 'max lat', 'false', 'miss', ...
        'grey', 'fls-st', 'mis-st', 'chatter', 'final rear m', 'final lateral m', 'run t s', 'latstop');
for c = 1:2
    M = SC(SC(:, 1) == c, :);
    fprintf('   %-20s %6.0fms %5d %5d %5d %7d %7d %7d  %.3f-%.3f  %.4f-%.4f  %4.1f-%4.1f %4d/%d\n', ...
            caseB{c, 1}, 1000 * max(M(:, 5)), sum(M(:, 6) > 0), sum(M(:, 7) > 0), sum(M(:, 8) > 0), ...
            sum(M(:, 9) > 0), sum(M(:, 10) > 0), sum(M(:, 11)), min(M(:, 13)), max(M(:, 13)), ...
            min(M(:, 14)), max(M(:, 14)), min(M(:, 15)), max(M(:, 15)), sum(M(:, 16)), size(M, 1));
end
fprintf('   CA2 §6.2 expects the truck to stop 0.20-0.50 m from the platform.\n');
fprintf('   latstop = runs where the truck was stopped by a LATERAL stop (grey zone, D9).\n');

fprintf('\nD  straight approach f = 0 (observation, not a check): start y0 = %.3f m\n', y0D);
for i = 1:size(SD, 1)
    fprintf('   run %d: lateral stop first shown at x = %6.2f m; truck stopped at x = %6.2f m,\n', ...
            i, SD(i, 2), SD(i, 3));
    fprintf('          rear gap %.2f m, lateral %.3f m, after %.1f s\n', SD(i, 4), SD(i, 1), SD(i, 5));
end

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);
codes = [LP.OFF, LP.CLEAR, LP.LAT_CAUTION, LP.REAR_CAUTION, LP.DEGRADED, LP.LAT_STOP, LP.REAR_STOP];
labs  = {'off', 'clear', 'lat caution', 'rear caution', 'degraded', 'lat stop', 'rear stop'};
lvl = @(L) arrayfun(@(v) find(codes == v), L);
for c = 1:2
    lg = RB{c}.out.log;
    subplot(3, 2, c);
    plot(lg.t, lg.rear_gap, 'r-', lg.t, lg.lat_gap, 'b-');  hold on;
    plot(lg.t([1 end]), p.thr.rear_caution * [1 1], 'r:', lg.t([1 end]), p.thr.rear_stop * [1 1], 'r--');
    plot(lg.t([1 end]), p.thr.lat_caution * [1 1], 'b:', lg.t([1 end]), p.thr.lat_stop * [1 1], 'b--');
    hold off;  grid on;  box on;  ylim([0 6]);  ylabel('true gap (m)');
    legend({'rear', 'lateral'}, 'Location', 'northeast');
    title(sprintf('B%d %s, closed loop', c, caseB{c, 1}));
    subplot(3, 2, c + 2);
    stairs(lg.t, lvl(lg.lamp), 'k-', 'LineWidth', 1.2);
    set(gca, 'YTick', 1:numel(codes), 'YTickLabel', labs);  ylim([0.5 numel(codes) + 0.5]);
    grid on;  box on;  title('lamp state');
    subplot(3, 2, c + 4);
    plot(lg.t, 3.6 * lg.v, 'k-', 'LineWidth', 1.2);
    grid on;  box on;  ylim([0 4.5]);  xlabel('t (s)');  ylabel('speed (km/h)');
    title('driver speed (reacts 1.8 s after the lamp)');
end
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S5c_closed_loop.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 5c check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
