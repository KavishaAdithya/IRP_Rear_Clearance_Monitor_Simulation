% S9b_fault_layers  Step 9b check: the four fault-detection layers (O7, R4,
%   CA2 §7.1-7.5; monitor/fault_layers). Layers on (p.flt.layers_on).
%   Parts:
%     A  Layer 1 on hand-made inputs: ranger no frame 50 ms; LiDAR no scan
%        0.2 s; < 1,000 points in 2 scans; reference target (building wall,
%        A57) off by > 6 cm in 3 scans; start-up rule (A58)
%     B  Layer 2: a single outlier is held out (no fault); a step that stays
%        is confirmed on the next frame; no check during the first 4 frames
%        (A59) nor at a container end (rear, 20 ft / 40 ft front, A59);
%        LiDAR rear 22 cm, same rule
%     C  Layer 3: 30 cm rule on 2 scans; isolation (§7.3): one ranger / the
%        LiDAR / not isolated; coverage check (A60, D22); skip band
%     D  Layer 4 (EKF): no fault when healthy; a 15 cm ranger bias is
%        excluded within 0.3 s while the other ranger agrees
%     E  closed loop, O6 run 1 (same as S9a part C): healthy run unchanged by
%        the layers; each fault caught by the expected layer, degraded shown
%        within 300 ms (R4) where CA2 Table 14 gives a time; the two S9a
%        contact cases now end without contact; never clear once degraded
%     F  healthy gate: 20 healthy runs from the calibration seed block (not
%        the 600 of 9c): zero exclusions, zero degraded
%   About 15 min in Octave. Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p.flt.layers_on = true;
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;
LP = p.lamp;  dt = p.sim.dt;
rows = {};
yes = @(c) double(logical(c));
nr = p.rng.n;

% A healthy hand-made scan: every return pointing back (cos a < -0.3) lies on
% the building wall at x = -2.74 m, the rest at 5 m (about 3,200 valid points).
ang = (0:p.lid.points_per_scan - 1) * 2 * pi / p.lid.points_per_scan;
back = cos(ang) < -0.3;
rs = 5 * ones(size(ang));
rs(back) = (p.flt.ref_x - p.lid.x) ./ cos(ang(back));
rs = round(rs / p.lid.quant) * p.lid.quant;
noest = struct('lid_ok', false);
mkest = @(xr, a, ps) struct('lid_ok', true, 'rear_gap', xr - p.site.platform_x, ...
                            'corner_gap', a, 'x_r', xr, 'psi', ps);

%% A. Layer 1
F = fault_layers('init', p);  r0 = [1 1 1 1];  rx = true(1, nr);
for k = 1:100                                          % 1 s healthy, then L2 silent
    t = k * dt;  rxk = rx;  if t >= 0.5 - 1e-9, rxk(2) = false; end
    [F, ~, ~] = fault_layers('rng', F, t, r0, true(1, nr), rxk, p);
end
rows(end+1, :) = {'A1 ranger silent from 0.50 s: L2 excluded, Layer 1', 1, yes(F.excl(2) && F.layer(2) == 1 && sum(F.excl) == 1), 0};
rows(end+1, :) = {'A1 confirmed 50 ms after the last frame (0.49 s) [s]', 0.54, F.t_conf(2), 1e-9};
F = fault_layers('init', p);
for k = 1:100
    t = k * dt;
    if mod(k, 10) == 0 && t < 0.55, [F, ~] = fault_layers('scan', F, t, rs, ang, noest, NaN(1, nr), p); end
    F = fault_layers('step', F, t, NaN(1, nr), false, p);
end
rows(end+1, :) = {'A2 last scan 0.50 s: LiDAR excluded 0.2 s later [s]', 0.70, F.t_conf(5), 1e-9};
F = fault_layers('init', p);  rlow = rs;  rlow(1:2:end) = NaN;  rlow(2:4:end) = NaN;   % 800 points
[F, u1] = fault_layers('scan', F, 0.1, rlow, ang, noest, NaN(1, nr), p);  e1 = F.excl(5);
[F, u2] = fault_layers('scan', F, 0.2, rlow, ang, noest, NaN(1, nr), p);
rows(end+1, :) = {'A3 < 1,000 points: no fault after 1 scan, fault after 2', 1, yes(~e1 && F.excl(5) && F.layer(5) == 1 && u1 && ~u2), 0};
F = fault_layers('init', p);  ex = false(1, 4);  rb = rs;  rb(back) = rb(back) + 0.10;
for k = 1:4
    [F, ~] = fault_layers('scan', F, 0.1 * k, rb, ang, noest, NaN(1, nr), p);  ex(k) = F.excl(5);
end
rows(end+1, :) = {'A4 reference read 10 cm off: fault on the 3rd scan', 1, yes(isequal(ex, [false false true true])), 0};
rows(end+1, :) = {'A4 reference reading = -2.74 - 0.10 cos(a) median [m]', p.flt.ref_x - 0.10 * median(-cos(ang(back))), F.ref_x, 0.006};
F = fault_layers('init', p);  rb = rs;  rb(back) = rb(back) - 0.05;
for k = 1:5, [F, ~] = fault_layers('scan', F, 0.1 * k, rb, ang, noest, NaN(1, nr), p); end
rows(end+1, :) = {'A4 reference 5 cm off (inside 6 cm): no fault', 0, F.excl(5), 0};
mon = monitor_init(p);  lampA = NaN(1, 60);
for k = 1:60
    t = k * dt;  g = [NaN NaN NaN 1.2];  if t < 0.10 - 1e-9, g(4) = NaN; end
    [mon, wo] = warning_logic(mon, t, g, [], p, []);  lampA(k) = wo.lamp;
end
kA = find(lampA == LP.DEGRADED, 1);
rows(end+1, :) = {'A5 start-up rule: ranger from 0.10 s, no face: degraded [s]', 0.10 + p.flt.startup_time + p.lat.lamp, kA * dt, 1e-9};
rows(end+1, :) = {'A5 lamp dark before that', 1, yes(all(lampA(1:kA - 1) == LP.OFF)), 0};

%% B. Layer 2
F = fault_layers('init', p);  vb = NaN(1, 12);
seq = [1.00 1.01 1.00 1.02 1.01 1.50 1.02 1.01 1.00 1.02 1.01 1.00];   % one 49 cm outlier at frame 6
for k = 1:numel(seq)
    [F, ~, v] = fault_layers('rng', F, k * dt, [seq(k) 1 1 1], true(1, nr), true(1, nr), p);  vb(k) = v(1);
end
rows(end+1, :) = {'B1 single outlier: held out (frame 6 invalid), no fault', 1, yes(~vb(6) && all(vb([1:5 7:12])) && ~F.excl(1)), 0};
F = fault_layers('init', p);  seq = [1.00 1.01 1.00 1.02 1.01 1.21 1.22 1.21];   % +20 cm step at frame 6
for k = 1:numel(seq), [F, ~, ~] = fault_layers('rng', F, k * dt, [seq(k) 1 1 1], true(1, nr), true(1, nr), p); end
rows(end+1, :) = {'B2 20 cm step that stays: confirmed on frame 7 [s]', 7 * dt, F.t_conf(1), 1e-9};
rows(end+1, :) = {'B2 excluded by Layer 2', 2, F.layer(1), 0};
F = fault_layers('init', p);  F.xr = p.rng.x(1) - p.veh.container_len_20ft;      % L1 at a 20 ft front end
seq = [1.00 1.01 1.00 1.02 1.01 1.21 1.22 1.21];
for k = 1:numel(seq), [F, ~, ~] = fault_layers('rng', F, k * dt, [seq(k) 1 1 1], true(1, nr), true(1, nr), p); end
rows(end+1, :) = {'B2 same step at a 20 ft front end: no check (A59)', 0, F.excl(1), 0};
F = fault_layers('init', p);  F.xr = p.rng.x(1) - p.veh.container_len_40ft;      % ... and a 40 ft one
for k = 1:numel(seq), [F, ~, ~] = fault_layers('rng', F, k * dt, [seq(k) 1 1 1], true(1, nr), true(1, nr), p); end
rows(end+1, :) = {'B2 same step at a 40 ft front end: no check (A59)', 0, F.excl(1), 0};
F = fault_layers('init', p);  F.xr = p.rng.x(1) - 3.0;                            % mid-side: checked
for k = 1:numel(seq), [F, ~, ~] = fault_layers('rng', F, k * dt, [seq(k) 1 1 1], true(1, nr), true(1, nr), p); end
rows(end+1, :) = {'B2 same step mid-side (3 m from the corner): fault', 1, F.excl(1), 0};
F = fault_layers('init', p);  seq = [NaN 1.00 1.20 1.21 1.22 1.21 1.22];          % picks the target up at frame 2
for k = 1:numel(seq), [F, ~, ~] = fault_layers('rng', F, k * dt, [seq(k) 1 1 1], [~isnan(seq(k)) true true true], true(1, nr), p); end
rows(end+1, :) = {'B3 20 cm jump right after pick-up: no check (A59)', 0, F.excl(1), 0};
F = fault_layers('init', p);  seq = [1.00 1.01 1.00 1.02 1.01 1.17 1.01];          % 16 cm: inside the limit
for k = 1:numel(seq), [F, ~, ~] = fault_layers('rng', F, k * dt, [seq(k) 1 1 1], true(1, nr), true(1, nr), p); end
rows(end+1, :) = {'B4 16 cm jumps (limit 17 cm): accepted', 0, F.excl(1), 0};
F = fault_layers('init', p);  rg = [5.00 4.95 5.30 4.90 4.85 5.20 5.20];  us = false(1, 7);  ex = false(1, 7);
for k = 1:7
    [F, us(k)] = fault_layers('scan', F, 0.1 * k, rs, ang, mkest(rg(k), 1.0, 0), NaN(1, nr), p);  ex(k) = F.excl(5);
end
rows(end+1, :) = {'B5 LiDAR rear: one 35 cm jump held out, no fault', 1, yes(~us(3) && us(4) && ~ex(5)), 0};
rows(end+1, :) = {'B5 LiDAR rear: 35 cm step that stays: fault, Layer 2', 1, yes(ex(7) && ~ex(6) && F.layer(5) == 2), 0};

%% C. Layer 3 (rear corner at x = 3.0 m, a = 0.6 m, yaw 0: L3 and L4 beside it)
c3 = @(g, xr) l3_run(p, rs, ang, mkest(xr, 0.6, 0), g, 3);
F = c3([NaN NaN 0.60 0.95], 3.0);
rows(end+1, :) = {'C1 L4 35 cm off, L3 agrees: L4 excluded (Layer 3)', 1, yes(isequal(F.excl, [false false false true false]) && F.layer(4) == 3), 0};
F = fault_layers('init', p);
[F, ~] = fault_layers('scan', F, 0.1, rs, ang, mkest(3.0, 0.6, 0), [NaN NaN 0.60 0.95], p);
rows(end+1, :) = {'C1 one scan only: not yet (2 scans needed)', 0, sum(F.excl), 0};
F = c3([NaN NaN 0.95 0.98], 3.0);
rows(end+1, :) = {'C2 L3 and L4 agree, both 35 cm off: LiDAR excluded', 1, yes(isequal(F.excl, [false false false false true])), 0};
F = c3([NaN NaN NaN 0.95], 3.0);
rows(end+1, :) = {'C3 L4 alone 35 cm off: not isolated (degraded)', 1, yes(F.unisol && ~any(F.excl)), 0};
F = c3([0.60 NaN NaN NaN], 3.0);
rows(end+1, :) = {'C4 L1 sees the side line 2 m past the corner: LiDAR', 1, yes(isequal(F.excl, [false false false false true]) && F.layer(5) == 3), 0};
F = c3([1.50 NaN NaN NaN], 3.0);
rows(end+1, :) = {'C5 L1 sees something off the line past the corner: L1', 1, yes(isequal(F.excl, [true false false false false])), 0};
F = c3([NaN 2.00 NaN NaN], 3.3);
rows(end+1, :) = {'C6 L2 within 0.3 m of the corner: skipped', 0, sum(F.excl) + F.unisol, 0};

%% D. Layer 4: L3 and L4 beside a still container (x_r = 4 m, a = 0.6 m: L3 2 m and
%  L4 7 m from the corner, clear of the end bands, A59)
[Fh, ~] = l4_run(p, rs, ang, mkest(4.0, 0.6, 0), 0, 1.5);
rows(end+1, :) = {'D1 healthy: no fault, largest q below 1', 1, yes(~any(Fh.excl) && ~Fh.unisol && max(Fh.q4max) < 1), 0};
[Fb, tb] = l4_run(p, rs, ang, mkest(4.0, 0.6, 0), 0.20, 1.5);
rows(end+1, :) = {'D2 L4 +20 cm from 1.5 s: L4 excluded by Layer 4', 1, yes(isequal(Fb.excl, [false false false true false]) && Fb.layer(4) == 4), 0};
rows(end+1, :) = {'D2 within 0.3 s of the onset', 1, yes(Fb.t_conf(4) - tb <= p.lat.fault_max - p.lat.lamp + 1e-9), 0};
% The statistic is q = mean^2 / (H P H' + sig_w^2) (A62): check it by hand
% on a +12 cm bias at L4 (7 m from the corner) and record
% the smallest bias Layer 4 can catch at each ranger in this geometry.
[Fs, ~] = l4_run(p, rs, ang, mkest(4.0, 0.6, 0), 0.12, 1.5);
Hq = @(dx) [0, 0, 1, dx, 0];
Sq = @(dx) Hq(dx) * Fs.P * Hq(dx)' + p.flt.ekf_sig_w^2;
rows(end+1, :) = {'D3 L4 +12 cm: q = 0.12^2 / (HPH''+0.03^2) by hand', 0.12^2 / Sq(7.0), Fs.q4(4), 0.02 * 0.12^2 / Sq(7.0)};
bmin = sqrt(p.flt.ekf_nis_max * [Sq(2.0), Sq(7.0)]);       % L3 (2 m from corner), L4 (7 m)

%% E. Closed loop, O6 run 1 (S9a part C onsets)
F0 = struct('type', '', 'sensor', 0, 't_on', 0, 'b', 0, 'rate', 0, 'dur', 0, 'prob', 0, 'mag', [0 0], 'frac', 0);
mk = @(type, s, t_on) setfield(setfield(setfield(F0, 'type', type), 'sensor', s), 't_on', t_on); %#ok<SFLD>
pO = p1;  pO.flt.layers_on = false;
tic;
OH0 = s9a_run(pO, 1, []);
OH = s9a_run(p1, 1, []);
tC = round((OH.log.t(find(OH.log.rng_valid(:, 4), 1)) + 5) / dt) * dt;   % L4 sees the container 5 s
tL = 10.0;                                                               % LiDAR sees it from the start
caseE = {   % name, faults, sensor expected excluded (0 = not isolated is fine), layer, Table 14 limit [s]
 'L4 loss 0.5 s',             'loss',     4, 1, 0.070;
 'L4 bias +20 cm',            'bias',     4, 2, NaN;
 'LiDAR disconnect',          'ldisc',    5, 1, 0.220;
 'LiDAR point loss 80 %',     'lpl',      5, 1, NaN;
 'LiDAR bias +10 cm',         'lbias',    5, 1, NaN;
 'LiDAR stuck',               'lstuck',   5, 3, NaN;
 'L4 bias -20 cm + LiDAR stuck', 'simult', 0, 0, NaN;
 'LiDAR bias -15 cm from wake', 'wake',   5, 1, NaN};
OE = cell(size(caseE, 1), 1);  TON = zeros(size(caseE, 1), 1);
for c = 1:size(caseE, 1)
    switch caseE{c, 2}
        case 'loss',   f = mk('loss', 4, tC);  f.dur = 0.5;
        case 'bias',   f = mk('bias', 4, tC);  f.b = 0.20;
        case 'ldisc',  f = mk('disconnect', 5, tL);
        case 'lpl',    f = mk('point_loss', 5, tL);  f.frac = 0.8;
        case 'lbias',  f = mk('bias', 5, tL);  f.b = 0.10;
        case 'lstuck', f = mk('stuck', 5, tL);
        case 'simult', f = [mk('bias', 4, tC), mk('stuck', 5, tC)];  f(1).b = -0.20;
        case 'wake',   f = mk('bias', 5, 0);  f.b = -0.15;
    end
    OE{c} = s9a_run(p1, 1, f);  TON(c) = min([f.t_on]);
end
tE = toc;
rows(end+1, :) = {'E  healthy: lamp identical with and without layers', 1, yes(isequal(OH.log.lamp, OH0.log.lamp)), 0};
rows(end+1, :) = {'E  healthy: no exclusion, nothing unisolated', 0, sum(OH.flt.excl) + OH.flt.unisol, 0};
E = monitor_replay(OE{2}, p1);
rows(end+1, :) = {'E  replay = closed loop (lamp and fault state)', 1, ...
                  yes(isequal(E.lamp(:), OE{2}.log.lamp(:)) && isequal(E.excl, OE{2}.log.excl)), 0};
nc = 0;  clr = 0;
for c = 1:size(caseE, 1)
    o = OE{c};  Fo = o.flt;  L = o.log;  nm = sprintf('E  %-28s', caseE{c, 1});
    kd = find(L.lamp == LP.DEGRADED, 1);
    if isempty(kd), td = Inf; else, td = L.t(kd) - TON(c); end
    s = caseE{c, 3};
    if s > 0
        rows(end+1, :) = {[nm ' excluded, layer'], 1, yes(Fo.excl(s) && sum(Fo.excl) == 1 && Fo.layer(s) == caseE{c, 4}), 0};
    else
        rows(end+1, :) = {[nm ' detected (any)'], 1, yes(Fo.deg), 0};
    end
    if ~isnan(caseE{c, 5})                         % CA2 Table 14 total (detection + 20 ms lamp)
        rows(end+1, :) = {sprintf('%s degraded <= %.0f ms (Table 14)', nm, 1000 * caseE{c, 5}), 1, yes(td <= caseE{c, 5} + 1e-9), 0};
    end
    nc = nc + o.contact;
    if ~isempty(kd), clr = clr + any(L.lamp(kd:end) == LP.CLEAR); end
end
rows(end+1, :) = {'E  no contact in any fault case', 0, nc, 0};
rows(end+1, :) = {'E  never clear once degraded (R4)', 0, clr, 0};

%% F. Healthy gate: 20 runs from the calibration block (not the 600)
pc = p1;  pc.o6.seed_offset = p.flt.calib_seed_offset;
nF = 20;  fF = zeros(nF, 3);  tic;
for i = 1:nF
    dr = o6_draw(pc, 60 + i);                    % calibration seeds 61-80 (C9b used 1-60)
    run = s5d_run(dr.pd, dr.psi, dr.gamma, dr.L, dr.phase, dr.y0);
    run.v0 = dr.v0;  run.sr = dr.sr;
    o = simulate_run(dr.pd, run);
    fF(i, :) = [sum(o.flt.excl) + o.flt.unisol, any(o.log.lamp == LP.DEGRADED), o.contact];
end
tF = toc;
rows(end+1, :) = {'F  20 healthy runs: false faults (exclusions)', 0, sum(fF(:, 1) > 0), 0};
rows(end+1, :) = {'F  20 healthy runs: degraded shown', 0, sum(fF(:, 2)), 0};
rows(end+1, :) = {'F  20 healthy runs: contact', 0, sum(fF(:, 3)), 0};

%% Print
fprintf('\nStep 9b fault layers   (%s; Layer 4 limit %g)\n', p.version, p.flt.ekf_nis_max);
fprintf('%-60s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 100));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};
    pass = abs(dv) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    rs_ = 'PASS';  if ~pass, rs_ = 'FAIL'; end
    fprintf('%-60s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs_);
end
fprintf('%s\n', repmat('-', 1, 100));
fprintf('\nE  closed loop, O6 run 1 (%.0f s for %d runs): fault onset to detection (reported)\n', tE, size(caseE, 1) + 2);
fprintf('   %-30s %-8s %-18s %-12s %12s %12s %8s %8s\n', 'case', 'end', 'excluded', 'layer', 'confirm ms', 'degraded ms', 'rear m', 'min lat');
for c = 1:size(caseE, 1)
    o = OE{c};  Fo = o.flt;  L = o.log;  s = score_run(o, p1);
    kd = find(L.lamp == LP.DEGRADED, 1);  td = NaN;  if ~isempty(kd), td = L.t(kd) - TON(c); end
    tcf = min([Fo.t_conf, Fo.t_unisol]) - TON(c);
    ex = 'none';  if any(Fo.excl), ex = strjoin(arrayfun(@(j) sensor_name(j), find(Fo.excl), 'UniformOutput', false), '+'); end
    if Fo.unisol, ex = [ex ' (unisolated)']; end
    lay = mat2str(Fo.layer(Fo.excl));  if Fo.unisol, lay = sprintf('%s u%d', lay, Fo.layer_unisol); end
    fprintf('   %-30s %-8s %-18s %-12s %12.0f %12.0f %8.2f %8.3f\n', caseE{c, 1}, o.reason, ex, lay, 1000 * tcf, 1000 * td, s.final_rear, s.min_lat);
end
fprintf('\nD  Layer 4 sensitivity (still container, steady EKF): smallest bias that trips the\n');
fprintf('   limit %g: %.1f cm at a ranger 2 m from the corner, %.1f cm at 7 m (= sqrt(limit x (HPH''+3 cm^2))).\n', ...
        p.flt.ekf_nis_max, 100 * bmin(1), 100 * bmin(2));
fprintf('   Biases from 17 cm (a step) are also caught by Layer 2, from 30 cm by Layer 3.\n');
fprintf('\nF  healthy gate: %d runs, %.0f s\n', nF, tF);

if n_fail > 0
    error('Step 9b check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
