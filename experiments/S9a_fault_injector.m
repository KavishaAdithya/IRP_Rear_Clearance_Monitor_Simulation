% S9a_fault_injector  Step 9a check: the sensor fault injector (O7, CA2 §7.6).
%   sensors/fault_inject sits between the sensor models and the monitor
%   (Guide §4): the monitor sees only the faulty readings; which sensor is
%   faulty is logged for scoring only (out.log.flt). Sizes: A50-A56.
%   The monitor has NO fault layers yet (step 9b), so part C only REPORTS
%   what each fault does to the lamp today; nothing there is judged.
%   Parts:
%     A  injector on hand-made frames: each type does exactly its job, only
%        to its sensor and only from onset; nothing changes and no random
%        number is drawn before onset
%     B  fault_draw: sizes inside A50-A54, sensor share, point loss on the
%        LiDAR, simultaneous = two different sensors
%     C  closed loop (O6 run 1, onset 5 s after L4 first sees the
%        container): each fault run equals the
%        healthy run before onset; truth flags; the monitor's input is the
%        faulty reading (replay lamp = closed-loop lamp); lamp effect reported
%   About 4 min in Octave. Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;
LP = p.lamp;  dt = p.sim.dt;
rows = {};
yes = @(c) double(logical(c));
F0 = struct('type', '', 'sensor', 0, 't_on', 0, 'b', 0, 'rate', 0, 'dur', 0, ...
            'prob', 0, 'mag', [0 0], 'frac', 0);
mk = @(type, s, t_on) setfield(setfield(setfield(F0, 'type', type), 'sensor', s), 't_on', t_on); %#ok<SFLD>

%% A. Injector on hand-made frames
rd0 = struct('range', [1.00, 1.20, 1.50, 0.90], 'valid', true(1, 4), ...
             'amp', 500 * ones(1, 4), 'status', zeros(1, 4));
rng(1);  sc0.range = 1 + 2 * rand(1, p.lid.points_per_scan);
sc0.range(rand(1, p.lid.points_per_scan) < 0.3) = NaN;
sc0.range = round(sc0.range / p.lid.quant) * p.lid.quant;
sc0.ang_off = 0;  sc0.t_offset = zeros(1, p.lid.points_per_scan);
nv0 = sum(isfinite(sc0.range));
t_on = 1.0;

% A1 no fault: untouched, all frames arrive, no truth flag
fs = fault_inject('init', p, []);
[rd, fs] = fault_inject('rng', fs, rd0, 2.0, p);
[sc, fs] = fault_inject('lid', fs, sc0, 2.0, p);
rows(end+1, :) = {'A1 no fault: ranger frame unchanged, all arrive', 1, yes(isequal(rd.range, rd0.range) && all(rd.rx)), 0};
rows(end+1, :) = {'A1 no fault: LiDAR scan unchanged', 1, yes(isequaln(sc.range, sc0.range)), 0};
rows(end+1, :) = {'A1 no fault: no truth flag', 0, sum(fault_inject('truth', fs, 2.0)), 0};

% A2 before onset: nothing changes and no random number is drawn (every type)
types = {'bias', 'stuck', 'loss', 'drift', 'outliers', 'point_loss', 'disconnect'};
ok = true;
for c = 1:numel(types)
    for s = [4, 5]
        if strcmp(types{c}, 'point_loss') && s < 5, continue; end
        f = mk(types{c}, s, t_on);  f.b = 0.2;  f.rate = 0.1;  f.dur = 0.5;  f.prob = 1;  f.mag = [0.3 1.5];  f.frac = 1;
        fs = fault_inject('init', p, f);
        rng(7);  [rd, fs] = fault_inject('rng', fs, rd0, t_on - dt, p);  [sc, fs] = fault_inject('lid', fs, sc0, t_on - dt, p);
        r_after = rand;  rng(7);  r_ref = rand;
        ok = ok && isequaln(rd.range, rd0.range) && all(rd.rx) && isequaln(sc.range, sc0.range) ...
                && r_after == r_ref && ~any(fault_inject('truth', fs, t_on - dt));
    end
end
rows(end+1, :) = {'A2 before onset: all types leave readings, rand, truth', 1, yes(ok), 0};

% A3 ranger bias on L2: +13.7 cm -> 1 cm grid; other rangers untouched
f = mk('bias', 2, t_on);  f.b = 0.137;
fs = fault_inject('init', p, f);
[rd, fs] = fault_inject('rng', fs, rd0, t_on, p);
rows(end+1, :) = {'A3 ranger bias: L2 reading = 1.20 + 0.14 [m]', 1.34, rd.range(2), 1e-12};
rows(end+1, :) = {'A3 ranger bias: other rangers unchanged', 1, yes(isequal(rd.range([1 3 4]), rd0.range([1 3 4]))), 0};
rows(end+1, :) = {'A3 ranger bias: truth = L2 only, from onset', 1, yes(isequal(fault_inject('truth', fs, t_on), [false true false false false])), 0};
f.b = -1.0;  fs = fault_inject('init', p, f);
[rd, fs] = fault_inject('rng', fs, rd0, t_on, p);
rows(end+1, :) = {'A4 ranger bias below 0.2 m: clamped (D3) [m]', p.rng.range_min, rd.range(2), 1e-12};

% A5 ranger drift on L3: offset = rate x (t - t_on)
f = mk('drift', 3, t_on);  f.rate = -0.07;
fs = fault_inject('init', p, f);
[rd, fs] = fault_inject('rng', fs, rd0, t_on + 2.0, p);
rows(end+1, :) = {'A5 ranger drift: L3 after 2 s at -7 cm/s [m]', 1.50 - 0.14, rd.range(3), 1e-12};

% A6 stuck L1: last frame before onset repeated
f = mk('stuck', 1, t_on);  fs = fault_inject('init', p, f);
rdA = rd0;  rdA.range(1) = 0.77;
[~, fs] = fault_inject('rng', fs, rdA, t_on - dt, p);
st = true;
for k = 0:99
    rdB = rd0;  rdB.range(1) = 2 + 0.01 * k;  rdB.valid(1) = mod(k, 3) > 0;
    [rd, fs] = fault_inject('rng', fs, rdB, t_on + k * dt, p);
    st = st && rd.range(1) == 0.77 && rd.valid(1);
end
rows(end+1, :) = {'A6 ranger stuck: L1 = last frame before onset, 1 s', 1, yes(st), 0};

% A7 loss on L4 for 0.5 s; A8 disconnect on L4
f = mk('loss', 4, t_on);  f.dur = 0.5;  fs = fault_inject('init', p, f);
tt = t_on + (0:99) * dt;  rx = true(1, 100);  tr = false(1, 100);
for k = 1:100
    [rd, fs] = fault_inject('rng', fs, rd0, tt(k), p);
    rx(k) = rd.rx(4);  tr(k) = any(fault_inject('truth', fs, tt(k)));
end
rows(end+1, :) = {'A7 ranger loss: frames missing for 0.5 s [frames]', 50, sum(~rx), 0};
rows(end+1, :) = {'A7 ranger loss: missing = first 50, then back', 1, yes(all(~rx(1:50)) && all(rx(51:end))), 0};
rows(end+1, :) = {'A7 ranger loss: truth only during the loss', 1, yes(isequal(tr, ~rx)), 0};
f = mk('disconnect', 4, t_on);  fs = fault_inject('init', p, f);
gone = true;
for k = 0:299
    [rd, fs] = fault_inject('rng', fs, rd0, t_on + k * dt, p);
    gone = gone && ~rd.rx(4) && ~rd.valid(4) && isnan(rd.range(4)) && all(rd.rx(1:3));
end
rows(end+1, :) = {'A8 ranger disconnect: no L4 frame for 3 s, rest fine', 1, yes(gone), 0};

% A9 ranger outliers on L2: share of frames hit, size 30-150 cm
f = mk('outliers', 2, t_on);  f.prob = p.fi.rng_outlier_prob;  f.mag = p.fi.outlier_mag;
fs = fault_inject('init', p, f);  rng(11);
nO = 20000;  d = zeros(1, nO);
for k = 1:nO
    [rd, fs] = fault_inject('rng', fs, rd0, t_on + k * dt, p);
    d(k) = rd.range(2) - rd0.range(2);
end
hit = abs(d) > 1e-9;  ad = abs(d(hit));
rows(end+1, :) = {'A9 ranger outliers: share of frames hit', p.fi.rng_outlier_prob, mean(hit), 0.01};
rows(end+1, :) = {'A9 ranger outliers: size inside 0.30-1.50 m (clamp aside)', 1, ...
                  yes(all(ad(d(hit) > 0) >= 0.30 - 0.005 & ad(d(hit) > 0) <= 1.50 + 0.005)), 0};
rows(end+1, :) = {'A9 ranger outliers: both signs, about half each', 0.5, mean(d(hit) > 0), 0.03};

% A10-A15 LiDAR
f = mk('bias', 5, t_on);  f.b = -0.15;  fs = fault_inject('init', p, f);
[sc, fs] = fault_inject('lid', fs, sc0, t_on, p);
v = isfinite(sc0.range);
rows(end+1, :) = {'A10 LiDAR bias -15 cm: every return moved (max error) [m]', 0, max(abs(sc.range(v) - sc0.range(v) + 0.15)), 1e-9};
rows(end+1, :) = {'A10 LiDAR bias: lost points stay lost', 1, yes(all(isnan(sc.range(~v)))), 0};
f = mk('stuck', 5, t_on);  fs = fault_inject('init', p, f);
scA = sc0;  scA.ang_off = 0.0007;
[~, fs] = fault_inject('lid', fs, scA, t_on - 0.1, p);
scB = sc0;  scB.range = sc0.range + 0.5;  scB.ang_off = 0.0003;
[sc, fs] = fault_inject('lid', fs, scB, t_on + 0.5, p);
rows(end+1, :) = {'A11 LiDAR stuck: same scan and angle grid again', 1, yes(isequaln(sc.range, scA.range) && sc.ang_off == scA.ang_off), 0};
f = mk('loss', 5, t_on);  f.dur = 0.35;  fs = fault_inject('init', p, f);
got = zeros(1, 6);
for k = 0:5
    [sc, fs] = fault_inject('lid', fs, sc0, t_on + 0.1 * k, p);  got(k + 1) = ~isempty(sc);
end
rows(end+1, :) = {'A12 LiDAR loss 0.35 s: scans 0-3 missing, then back', 1, yes(isequal(got, [0 0 0 0 1 1])), 0};
f = mk('outliers', 5, t_on);  f.prob = p.fi.lid_outlier_prob;  f.mag = p.fi.outlier_mag;
fs = fault_inject('init', p, f);  rng(12);  sh = zeros(1, 50);
for k = 1:50
    [sc, fs] = fault_inject('lid', fs, sc0, t_on + 0.1 * k, p);
    sh(k) = mean(abs(sc.range(v) - sc0.range(v)) > 1e-9 | isnan(sc.range(v)));
end
rows(end+1, :) = {'A13 LiDAR outliers: share of target points hit', p.fi.lid_outlier_prob, mean(sh), 0.005};
f = mk('point_loss', 5, t_on);  f.frac = 0.7;  fs = fault_inject('init', p, f);  rng(13);  kept = zeros(1, 50);
for k = 1:50
    [sc, fs] = fault_inject('lid', fs, sc0, t_on + 0.1 * k, p);  kept(k) = sum(isfinite(sc.range)) / nv0;
end
rows(end+1, :) = {'A14 LiDAR point loss 70 %: share of returns kept', 0.30, mean(kept), 0.01};
f = mk('disconnect', 5, t_on);  fs = fault_inject('init', p, f);
none = true;
for k = 0:30, [sc, fs] = fault_inject('lid', fs, sc0, t_on + 0.1 * k, p);  none = none && isempty(sc); end
rows(end+1, :) = {'A15 LiDAR disconnect: no scan for 3 s', 1, yes(none), 0};
f = [mk('bias', 1, t_on), mk('disconnect', 5, t_on)];  f(1).b = 0.2;
fs = fault_inject('init', p, f);
[rd, fs] = fault_inject('rng', fs, rd0, t_on, p);  [sc, fs] = fault_inject('lid', fs, sc0, t_on, p);
rows(end+1, :) = {'A16 two faults: L1 biased, LiDAR gone, L2-L4 fine', 1, ...
                  yes(abs(rd.range(1) - 1.2) < 1e-12 && isempty(sc) && isequal(rd.range(2:4), rd0.range(2:4))), 0};
rows(end+1, :) = {'A16 two faults: truth = L1 and LiDAR', 1, yes(isequal(fault_inject('truth', fs, t_on), [true false false false true])), 0};

%% B. fault_draw
rng(21);  nB = 5000;
sB = zeros(1, nB);  bB = zeros(1, nB);  rB = zeros(1, nB);  dB = zeros(1, nB);  pB = zeros(1, nB);
simok = true;  plok = true;
for k = 1:nB
    f = fault_draw(p, 'bias');       sB(k) = f.sensor;  bB(k) = f.b;
    f = fault_draw(p, 'drift');      rB(k) = f.rate;
    f = fault_draw(p, 'loss');       dB(k) = f.dur;
    f = fault_draw(p, 'point_loss'); pB(k) = f.frac;  plok = plok && f.sensor == 5;
    f = fault_draw(p, 'simultaneous');
    simok = simok && numel(f) == 2 && f(1).sensor ~= f(2).sensor && ...
            all(ismember({f.type}, p.fi.simult_types)) && all(isnan([f.t_on]));
end
rows(end+1, :) = {'B  |bias| inside 10-30 cm (A50)', 1, yes(all(abs(bB) >= 0.10 & abs(bB) <= 0.30)), 0};
rows(end+1, :) = {'B  bias sign: share positive', 0.5, mean(bB > 0), 0.03};
rows(end+1, :) = {'B  |drift rate| inside 5-10 cm/s (A51)', 1, yes(all(abs(rB) >= 0.05 & abs(rB) <= 0.10)), 0};
rows(end+1, :) = {'B  loss duration inside 0.3-1.0 s (A52)', 1, yes(all(dB >= 0.3 & dB <= 1.0)), 0};
rows(end+1, :) = {'B  point loss share inside 50-100 % (A54)', 1, yes(all(pB >= 0.5 & pB <= 1.0)), 0};
rows(end+1, :) = {'B  point loss always on the LiDAR', 1, yes(plok), 0};
rows(end+1, :) = {'B  sensor share, each of 5 (A56; largest gap from 0.2)', 0, max(abs(histc(sB, 1:5) / nB - 0.2)), 0.02};
rows(end+1, :) = {'B  simultaneous: 2 sensors, allowed types (A55)', 1, yes(simok), 0};

%% C. Closed loop: O6 run 1, onset 5 s after L4 first sees the container
% (L4 at x = 11 m sees the container only once the rear has passed it; the
% LiDAR sees it from the start).
iC = 1;
tic;
OH = s9a_run(p1, iC, []);
tC = round((OH.log.t(find(OH.log.rng_valid(:, 4), 1)) + 5) / dt) * dt;
caseC = {
 'healthy',                    [];
 'L4 bias +20 cm',             'bias';
 'L4 stuck',                   'stuck';
 'L4 loss 0.5 s',              'loss';
 'L4 drift -7 cm/s',           'drift';
 'L4 outliers',                'outliers';
 'LiDAR point loss 80 %',      'point_loss';
 'LiDAR disconnect',           'disconnect';
 'L4 bias -20 cm + LiDAR stuck','simultaneous';
 'LiDAR bias -15 cm from wake','wake'};
OC = cell(size(caseC, 1), 1);  OC{1} = OH;
for c = 2:size(caseC, 1)
    ty = caseC{c, 2};
    switch ty
        case '',            f = [];
        case 'bias',        f = mk('bias', 4, tC);  f.b = 0.20;
        case 'stuck',       f = mk('stuck', 4, tC);
        case 'loss',        f = mk('loss', 4, tC);  f.dur = 0.5;
        case 'drift',       f = mk('drift', 4, tC);  f.rate = -0.07;
        case 'outliers',    f = mk('outliers', 4, tC);  f.prob = p.fi.rng_outlier_prob;  f.mag = p.fi.outlier_mag;
        case 'point_loss',  f = mk('point_loss', 5, tC);  f.frac = 0.8;
        case 'disconnect',  f = mk('disconnect', 5, tC);
        case 'simultaneous', f = [mk('bias', 4, tC), mk('stuck', 5, tC)];  f(1).b = -0.20;
        case 'wake',        f = mk('bias', 5, 0);  f.b = -0.15;
    end
    OC{c} = s9a_run(p1, iC, f);
end
tCrun = toc;
H = OC{1}.log;  kOn = round(tC / dt) + 1;
same = true;  flg = true;  rep = true;
for c = 2:size(caseC, 1) - 1
    o = OC{c};  L = o.log;  k = min([kOn - 1, numel(L.t), numel(H.t)]);
    % Up to the step before onset: readings, lamp, pose and scans identical.
    same = same && isequaln(L.rng_range(1:k, :), H.rng_range(1:k, :)) && isequal(L.lamp(1:k), H.lamp(1:k)) ...
                && isequal(L.x(1:k), H.x(1:k));
    ns = sum(o.scans.t < tC - 1e-9);
    same = same && isequaln(o.scans.range(1:ns, :), OC{1}.scans.range(1:ns, :));
    % Truth flag: false before onset, on the right sensor after.
    fs_ = [o.fault.sensor];
    flg = flg && ~any(any(L.flt(1:kOn-1, :))) && all(any(L.flt(kOn, fs_), 1)) ...
              && ~any(any(L.flt(:, setdiff(1:5, fs_))));
    % The monitor saw the faulty readings: replaying them gives the same lamp.
    E = monitor_replay(o, p1);
    rep = rep && isequal(E.lamp(:), L.lamp(:));
end
rows(end+1, :) = {'C  fault runs = healthy run before onset (8 types)', 1, yes(same), 0};
rows(end+1, :) = {'C  truth flags: right sensor, from onset only', 1, yes(flg), 0};
rows(end+1, :) = {'C  replay of the faulty readings = closed-loop lamp', 1, yes(rep), 0};
Lb = OC{2}.log;
rows(end+1, :) = {'C  L4 bias: reading at onset = healthy + 0.20 m', 0.20, Lb.rng_range(kOn, 4) - H.rng_range(kOn, 4), 1e-9};
Ld = OC{8}.log;  kd = find(OC{8}.scans.t >= tC - 1e-9, 1);
rows(end+1, :) = {'C  LiDAR disconnect: no scan after onset', 1, yes(isempty(kd)), 0};
Ll = OC{4}.log;
rows(end+1, :) = {'C  L4 loss: frames missing [frames]', 50, sum(~Ll.rng_rx(:, 4)), 0};

%% Print
fprintf('\nStep 9a fault injector   (%s)\n', p.version);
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

fprintf('\nC  What each fault does to the lamp TODAY (no fault layers yet; reported, not judged)\n');
fprintf('   O6 run 1 (%s), onset %.2f s; %.0f s for %d runs\n', sprintf('%.0f ft, f0 %.3f', OC{1}.run.L / 0.3048, OC{1}.f0), tC, tCrun, size(caseC, 1));
fprintf('   %-30s %-9s %8s %8s %8s %8s %9s %s\n', 'case', 'end', 'rear m', 'lat m', 'min lat', 'degr.', 'dark s', 'lamp vs healthy after onset');
for c = 1:size(caseC, 1)
    o = OC{c};  L = o.log;  s = score_run(o, p1);
    k = min(numel(L.lamp), numel(H.lamp));  kk = kOn:k;
    if c == 1, dif = '-';
    else
        j = find(L.lamp(kk) ~= H.lamp(kk), 1);
        if isempty(j), dif = 'same';
        else, dif = sprintf('differs from %.2f s (healthy %s, fault %s)', L.t(kk(j)), lamp_name(H.lamp(kk(j)), LP), lamp_name(L.lamp(kk(j)), LP)); end
    end
    fprintf('   %-30s %-9s %8.3f %8.3f %8.3f %8d %9.2f %s\n', caseC{c, 1}, o.reason, s.final_rear, s.final_lat, ...
            s.min_lat, sum(L.lamp == LP.DEGRADED), dt * sum(L.lamp == LP.OFF), dif);
end
fprintf('   rear / lat m = final true gaps; "degr." = steps showing degraded (today only from the\n');
fprintf('   "gap missing" rule, CA2 §7.5: no LiDAR scan -> rear gap unavailable); "dark s" = lamp dark (A33).\n');

if n_fail > 0
    error('Step 9a check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
