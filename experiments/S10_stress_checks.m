% S10_stress_checks  Step 10b: hand checks of the O8 stress hooks (A68-A74, D23).
%   A  regression: the hooks are neutral by default (a closed-loop O6 run with
%      layers on is identical with and without p.env; the O8 'healthy' cell
%      equals o6_one_run).
%   B  one hand number per condition on a still 40 ft container (rear corner
%      at x = 2 m, near side 1.7 m from the wall, yaw 0), nominal sensors
%      (no noise) so every value is exact:
%      B1 dark paint, B2 rain/fog, B3 fouled window, B4 ranger multipath,
%      B5 LiDAR side loss, B6 knocked bracket, B7 worker, B8 no slowing,
%      B9 cell set-up (overspeed spacing, fouled ranger in turn).
%   Run time: about 1-2 min in Octave.

clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), fullfile(root, 'sensors'), ...
        fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p.sens.lid_perfect = false;  p.sens.rng_perfect = false;
yes = @(c) double(logical(c));
rows = {};
bay = bay_geometry(p);
L40 = p.veh.container_lengths(2);
g = container_geometry(struct('x', 2.0, 'y', 1.7, 'psi', 0, 'gamma', 0), L40, p);
sr = sensor_realisation(p, 'nominal');
amp_hand = @(rho, r) p.rng.amp_floor * rho / r^2 / p.rng.sig_ref;   % A12, square-on

%% A. Regression: hooks neutral by default
p1 = p;  p1.flt.layers_on = true;
dr = o6_draw(p1, 1);
[rowA, outA] = o6_one_run(p1, 1, dr);
p0 = rmfield(p1, 'env');  dr0 = o6_draw(p0, 1);
[rowB, outB] = o6_one_run(p0, 1, dr0);
rows(end+1, :) = {'A  O6 run 1 identical with / without p.env (lamp, x)', 1, ...
                  yes(isequal(outA.log.lamp, outB.log.lamp) && isequal(outA.log.x, outB.log.x)), 0};
rows(end+1, :) = {'A  ... and the same sensor exclusions', 1, yes(isequal(outA.log.excl, outB.log.excl)), 0};
C = o8_cells(p1);
rowC = o8_one_run(p1, C(1), 1);
rows(end+1, :) = {'A  O8 healthy cell = o6_one_run (final rear gap)', rowA.final_rear, rowC.final_rear, 0};
rows(end+1, :) = {'A  O8 cell count (1 + 3+4+3+3+3+4 + 2 + 2)', 25, numel(C), 0};

%% B1. Dark paint (A68)
rd = ranger_model(g, bay, p, setfield(sr, 'paint_refl', 0.05));
rows(end+1, :) = {'B1 ranger Amp at 5 % paint, 1.7 m (hand 108.1)', amp_hand(0.05, 1.7), rd.amp(2), 0.5};
rows(end+1, :) = {'B1 ... reading valid (Amp >= 100)', 1, yes(rd.valid(2)), 0};
rd = ranger_model(g, bay, p, setfield(sr, 'paint_refl', 0.04));
rows(end+1, :) = {'B1 4 % paint: weak, invalid (hand Amp 86.5)', 0, yes(rd.valid(2)), 0};
sc = lidar_model(g, bay, p, setfield(sr, 'paint_refl', 0.03), 0);
o = [bay.lid_x, bay.lid_y];  xy = sc.xy;
onc = xy(:, 1) > 1.95;                                          % container points (building is at x < 0)
rmax = max(sqrt(sum((xy(onc, :) - o).^2, 2)));
rows(end+1, :) = {'B1 LiDAR 3 % paint: reach <= 15 sqrt(0.3) = 8.22 m', 1, yes(rmax <= 15 * sqrt(0.3) + 0.01), 0};

%% B2. Rain / fog (A69)
pa = p;  pa.env.atten_db = 10;
r0 = ranger_model(g, bay, p, sr);  ra = ranger_model(g, bay, pa, sr);
rows(end+1, :) = {'B2 ranger Amp ratio at 10 dB, 1.7 m (hand 0.786)', 10^(-(10 / 16.3) * 1.7 / 10), ra.amp(2) / r0.amp(2), 1e-3};
s0 = lidar_model(g, bay, p, sr, 0);  sa = lidar_model(g, bay, pa, sr, 0);
rows(end+1, :) = {'B2 LiDAR: fewer valid points at 10 dB', 1, yes(sum(sa.valid) < sum(s0.valid)), 0};

%% B3. Fouled window (A70)
pf = p;  pf.env.rng_foul = [1 1 0.25 1];
rf = ranger_model(g, bay, pf, sr);
rows(end+1, :) = {'B3 L3 Amp x 0.25', 0.25, rf.amp(3) / r0.amp(3), 1e-9};
rows(end+1, :) = {'B3 L2 unchanged', r0.amp(2), rf.amp(2), 1e-9};

%% B4. Ranger multipath (A71)
pm = p;  pm.env.rng_mp_prob = 1;
rng(1, 'twister');  sh = [];
for k = 1:50
    rm = ranger_model(g, bay, pm, sr);
    sh = [sh, rm.range(2:4) - 1.7]; %#ok<AGROW>
end
okm = (abs(sh) >= 0.30 - 1e-9 & abs(sh) <= 1.50 + 1e-9) | abs(sh + 1.5) < 1e-9;   % 0.2 m clamp (D3)
rows(end+1, :) = {'B4 every frame moved by 30-150 cm (or clamped)', 1, yes(all(okm)), 0};
rows(end+1, :) = {'B4 both signs seen', 1, yes(any(sh > 0) && any(sh < 0)), 0};

%% B5. LiDAR side loss (A71)
ps = p;  ps.env.lid_side_loss = 1;
ss = lidar_model(g, bay, ps, sr, 0);
rear_n = @(xy) sum(abs(xy(:, 1) - 2.0) < 0.03 & xy(:, 2) > 1.75);   % off the corner (side points there)
side_n = @(xy) sum(abs(xy(:, 2) - 1.7) < 0.03 & xy(:, 1) > 2.1);
rows(end+1, :) = {'B5 healthy scan has near-side points', 1, yes(side_n(s0.xy) > 20), 0};
rows(end+1, :) = {'B5 100 % side loss: no side points left', 0, side_n(ss.xy), 0};
rows(end+1, :) = {'B5 ... rear-face points kept', rear_n(s0.xy), rear_n(ss.xy), 0};

%% B6. Knocked bracket (A72)
py = p;  py.env.lid_yaw_deg = 1;
sy = lidar_model(g, bay, py, sr, 0);
rows(end+1, :) = {'B6 ranges unchanged (rays at the true angles)', 1, yes(isequaln(sy.range, s0.range)), 0};
rows(end+1, :) = {'B6 reported angles turned by 1 deg', deg2rad(1), max(sy.angle - s0.angle), 1e-12};
rows(end+1, :) = {'B6 grid offset carries it (monitor input)', deg2rad(1), sy.ang_off - s0.ang_off, 1e-12};
dpt = sqrt(sum((sy.xy - s0.xy).^2, 2));  r_pt = sqrt(sum((s0.xy - o).^2, 2));
rows(end+1, :) = {'B6 point shift = r x 1 deg (largest, hand)', max(r_pt) * 2 * sin(deg2rad(0.5)), max(dpt), 1e-6};

%% B7. Worker in the lateral gap (A73)
pw = p;  pw.env.worker = p.o8.worker(1, :);
rw = ranger_model(g, bay, pw, sr);
rows(end+1, :) = {'B7 L2 reads the worker: clamped at 0.2 m (D3)', 0.2, rw.range(2), 1e-9};
rows(end+1, :) = {'B7 L3 still reads the container (1.7 m)', r0.range(3), rw.range(3), 1e-9};
sw = lidar_model(g, bay, pw, sr, 0);
w = p.o8.worker(1, :);
inw = abs(sw.xy(:, 1) - w(1)) <= w(3) / 2 + 0.03 & abs(sw.xy(:, 2) - w(2)) <= w(3) / 2 + 0.03;
rows(end+1, :) = {'B7 LiDAR sees the worker (>= 5 points)', 1, yes(sum(inw) >= 5), 0};

%% B8. No slowing at caution (A74)
pn = p;  pn.env.ignore_caution = true;  LP = p.lamp;
rows(end+1, :) = {'B8 default driver: caution acted on', 1, yes(strcmp(lamp_to_event(LP.LAT_CAUTION, false(1, 3), p), 'caution')), 0};
rows(end+1, :) = {'B8 no-slowing driver: caution ignored', 1, yes(isempty(lamp_to_event(LP.LAT_CAUTION, false(1, 3), pn))), 0};
rows(end+1, :) = {'B8 ... still stops at the rear stop', 1, yes(strcmp(lamp_to_event(LP.REAR_STOP, false(1, 3), pn), 'stop')), 0};
rows(end+1, :) = {'B8 ... and at degraded (D12)', 1, yes(strcmp(lamp_to_event(LP.DEGRADED, false(1, 3), pn), 'stop')), 0};

%% B9. Cell set-up
cs = C(strcmp({C.cond}, 'speed'));
d1 = o8_apply(p1, o6_draw(p1, 1), cs, 1);  d60 = o8_apply(p1, o6_draw(p1, 60), cs, 60);
rows(end+1, :) = {'B9 overspeed run 1 = 4.017 km/h', 4 + 2 * 0.5 / 60, 3.6 * d1.v0, 1e-9};
rows(end+1, :) = {'B9 overspeed run 60 = 5.983 km/h', 4 + 2 * 59.5 / 60, 3.6 * d60.v0, 1e-9};
cf = C(strcmp({C.cond}, 'foul'));  d6 = o8_apply(p1, o6_draw(p1, 6), cf(1), 6);
rows(end+1, :) = {'B9 fouled ranger of run 6 = L2', 2, find(d6.pd.env.rng_foul < 1), 0};
rows(end+1, :) = {'B9 o8_apply draws nothing (stream as healthy)', 1, ...
                  yes(isequal(dr.sr, o8_apply(p1, o6_draw(p1, 1), C(end), 1).sr)), 0};

%% Print
fprintf('Step 10b O8 stress hooks   (%s)\n', p.version);
fprintf('%-56s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 96));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};  pass = abs(dv) <= rows{i, 4};  n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-56s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 96));
if n_fail == 0
    fprintf('All %d checks PASSED.\n', size(rows, 1));
else
    fprintf('%d of %d checks FAILED.\n', n_fail, size(rows, 1));
end
