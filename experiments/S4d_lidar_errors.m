% S4d_lidar_errors  Build step 4d check: RPLIDAR S3 error terms against the R3 budget.
%   Same structure as S4b (rangers): hand numbers for each term, then a still
%   container Monte Carlo (worst case vs RSS vs Monte Carlo, the O4 output for
%   the LiDAR), then a full docking run.
%   The error of a sample = reported distance - distance the same sample would
%   report with no errors (same pose, same angle grid). The no-error scan is
%   rebuilt by calling lidar_model again with a 'clean' realisation and the
%   same angle offset, so beam geometry never counts as error.
%   Inputs: none. Output: PASS/FAIL table, results/S4d_lidar_errors.png; stops
%   with an error if any check fails.
%   Checks:
%     A  per-run draws: bounds, mean, spread
%     B  each fixed term moves a reading by its hand value
%     C  per-sample noise, 10 mm rounding and the angle-grid offset
%     D  still container, 2,000 random realisations: worst case, RSS, R3
%     E  same seed gives the same scan; next seed a different one
%     F  full docking run with random errors: every sample inside the worst case

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
p.sens.lid_perfect = false;
p.sens.rng_perfect = true;                  % rangers not needed here (faster)
bay = bay_geometry(p);
seed = p.runs.seed_base;
L40 = p.veh.container_len_40ft;
o = [p.lid.x, p.lid.y];
xb = p.site.building_x_back;
step = deg2rad(p.lid.ang_res_deg);
pose = @(x, y, psi) container_geometry(struct('x', x, 'y', y, 'psi', psi, 'gamma', 0), L40, p);
clean = @(sr) setfield(setfield(setfield(setfield(sr, 'lid_errors_on', false), ...
               'lid_mount', 0), 'lid_drift', 0), 'lid_surface', 0);   %#ok<SFLD>
on_bldg = @(xy) abs(xy(:, 2) - p.site.wall_y) < 1e-6 | abs(xy(:, 1) - xb) < 1e-6;
rows = {};

%% Hand numbers (metres)
s_u = @(a) a / sqrt(3);
k = p.lid.noise_trunc / p.lid.sigma;                       % 1.5: cut at 1.5 sigma
phi_k = exp(-k^2 / 2) / sqrt(2 * pi);
s_noise = p.lid.sigma * sqrt(1 - 2 * k * phi_k / erf(k / sqrt(2)));   % 1.49 cm
s_quant = s_u(p.lid.quant / 2);                            % 0.29 cm
s_surf  = s_u(p.lid.surface_var);                          % 1.44 cm
s_mount = s_u(p.lid.mount_tol);                            % 0.58 cm
s_drift = s_u(p.lid.drift_tol);                            % 0.58 cm
s_cont  = sqrt(s_noise^2 + s_quant^2 + s_surf^2 + s_mount^2 + s_drift^2);   % 2.25 cm
s_bldg  = sqrt(s_noise^2 + s_quant^2 + s_mount^2 + s_drift^2);              % 1.72 cm
wc_cont = p.lid.worst_case_err_ca4;                        % 8.0 cm
wc_bldg = wc_cont - p.lid.surface_var;                     % 5.5 cm

%% A. Per-run draws (20,000 realisations)
M = 20000;
rng(seed, 'twister');
Dm = zeros(M, 1);  Dd = Dm;  Ds = Dm;
for m = 1:M
    sr = sensor_realisation(p, 'random');
    Dm(m) = sr.lid_mount;  Dd(m) = sr.lid_drift;  Ds(m) = sr.lid_surface;
end
T = {'lid_mount', Dm, p.lid.mount_tol; 'lid_drift', Dd, p.lid.drift_tol; 'lid_surface', Ds, p.lid.surface_var};
for j = 1:size(T, 1)
    v = T{j, 2};  a = T{j, 3};
    rows(end+1, :) = {sprintf('A  %-11s max |draw| <= %.3f m', T{j, 1}, a), 1, double(max(abs(v)) <= a), 0}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('A  %-11s sigma / (a/sqrt3)', T{j, 1}), 1, std(v) / s_u(a), 0.03}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('A  %-11s mean / (a/sqrt3)', T{j, 1}), 0, mean(v) / s_u(a), 0.03}; %#ok<SAGROW>
end
% The paint and ranger draws come first, so adding the LiDAR draws left them
% unchanged (S4b results stay the same). Hand: regenerate the first draws from
% the same seed in the same order as sensor_realisation.
rng(seed, 'twister');  sr1 = sensor_realisation(p, 'random');
rng(seed, 'twister');  rand;                % paint
hand_mount = p.rng.mount_tol * (2 * rand(1, p.rng.n) - 1);
rows(end+1, :) = {'A  ranger draws unchanged by LiDAR terms', 0, max(abs(sr1.rng_mount - hand_mount)), 0};

%% B. One fixed term at a time (nominal: no noise, no rounding, no grid offset)
% Container rear face square-on at 4.0 m on the 0 deg ray; building back face
% at 2.74 m on the 180 deg ray. Hand: each term adds exactly its value, and the
% surface term moves container samples only.
base = sensor_realisation(p, 'nominal');
g4 = pose(4.0, 0.151, 0);
i0 = 1;  i180 = p.lid.points_per_scan / 2 + 1;
cases = {'lid_mount', +0.010, 4.010, 2.750;
         'lid_drift', -0.010, 3.990, 2.730;
         'lid_surface', +0.025, 4.025, 2.740};
for j = 1:size(cases, 1)
    sr = base;  sr.(cases{j, 1}) = cases{j, 2};
    sc = lidar_model(g4, bay, p, sr);
    rows(end+1, :) = {sprintf('B  %s %+.3f: container 0 deg (m)', cases{j, 1}, cases{j, 2}), cases{j, 3}, sc.range(i0), 1e-9}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('B  %s %+.3f: building 180 deg (m)', cases{j, 1}, cases{j, 2}), cases{j, 4}, sc.range(i180), 1e-9}; %#ok<SAGROW>
end

%% C. Per-sample noise, rounding and grid offset (no fixed terms)
% Hand: error sigma = sqrt(s_noise^2 + s_quant^2) = 1.51 cm; |error| <= 3.5 cm;
% outputs on the 1 cm grid; grid offsets uniform in [0, 0.1125 deg): mean 0.0563 deg.
sr = base;  sr.lid_errors_on = true;
g = pose(4.003, 0.151, 0);                  % 4.003 m so rounding is not degenerate
nC = 300;
eC = [];  rC = [];  offC = zeros(nC, 1);
rng(seed + 1, 'twister');
for i = 1:nC
    sc = lidar_model(g, bay, p, sr);
    sct = lidar_model(g, bay, p, clean(sr), sc.ang_off);
    v = sc.valid;
    eC = [eC; sc.range(v)' - sct.range(v)']; %#ok<AGROW>
    rC = [rC; sc.range(v)']; %#ok<AGROW>
    offC(i) = sc.ang_off;
end
rows(end+1, :) = {'C  outputs on the 1 cm grid', 1, double(all(abs(100 * rC - round(100 * rC)) < 1e-9)), 0};
rows(end+1, :) = {'C  max |err| <= 3 + 0.5 cm', 1, double(max(abs(eC)) <= p.lid.noise_trunc + p.lid.quant / 2 + 1e-9), 0};
rows(end+1, :) = {'C  sigma (m), hand sqrt(1.49^2+0.29^2) cm', sqrt(s_noise^2 + s_quant^2), std(eC), 0.03 * sqrt(s_noise^2 + s_quant^2)};
rows(end+1, :) = {'C  mean (m)', 0, mean(eC), 0.0005};
rows(end+1, :) = {'C  grid offsets inside one step', 1, double(all(offC >= 0 & offC < step)), 0};
% Standard error of the mean of nC uniform draws: step/sqrt(12 nC) = 0.0019 deg.
rows(end+1, :) = {'C  grid offset mean (deg), hand 0.0563', p.lid.ang_res_deg / 2, rad2deg(mean(offC)), 0.008};

%% D. Still container, random realisations (O4 accuracy for the LiDAR)
% Each realisation: new paint, mounting, drift, surface; 40 ft container with
% rear at x uniform in 1-16 m, yaw uniform 0-3 deg, near corner at y 0.151;
% 3 scans, each with its own noise and grid offset.
Nr = 2000;  Ns = 3;
rng(seed + 2, 'twister');
eCont = cell(Nr * Ns, 1);  eBldg = eCont;
mCont = NaN(Nr * Ns, 1);  nCont = zeros(Nr * Ns, 1);  dRear = NaN(Nr * Ns, 1);
q = 0;
for m = 1:Nr
    sr = sensor_realisation(p, 'random');
    d = 1 + 15 * rand;
    g = pose(d, 0.151, deg2rad(3 * rand));
    for s_ = 1:Ns
        sc = lidar_model(g, bay, p, sr);
        sct = lidar_model(g, bay, p, clean(sr), sc.ang_off);
        q = q + 1;
        v = sct.valid;
        b = false(size(v));  b(v) = on_bldg(sct.xy);
        e = sc.range - sct.range;
        eCont{q} = e(v & ~b)';  eBldg{q} = e(b)';
        mCont(q) = mean(e(v & ~b));  nCont(q) = nnz(v & ~b);  dRear(q) = d;
    end
end
eCont = vertcat(eCont{:});  eBldg = vertcat(eBldg{:});
srt = sort(abs(eCont));
pct = @(pc) srt(max(1, ceil(pc / 100 * numel(srt))));
rows(end+1, :) = {sprintf('D  container: max |err| <= %.1f cm', 100 * wc_cont), 1, double(max(abs(eCont)) <= wc_cont + 1e-9), 0};
rows(end+1, :) = {'D  container: sigma (m) vs RSS hand 2.25 cm', s_cont, std(eCont), 0.03 * s_cont};
rows(end+1, :) = {'D  container: mean (m)', 0, mean(eCont), 0.002};
rows(end+1, :) = {sprintf('D  building: max |err| <= %.1f cm', 100 * wc_bldg), 1, double(max(abs(eBldg)) <= wc_bldg + 1e-9), 0};
rows(end+1, :) = {'D  building: sigma (m) vs RSS hand 1.72 cm', s_bldg, std(eBldg), 0.03 * s_bldg};
rows(end+1, :) = {'D  R3: share of |err| > 15 cm', 0, mean(abs([eCont; eBldg]) > p.req.R3_tol), 0};
rows(end+1, :) = {'D  container seen in every scan (>= 5)', 1, double(all(nCont >= p.proc.lid_cluster_min)), 0};

%% E. Reproducibility
rr = NaN(3, p.lid.points_per_scan);
for t = 1:3
    rng(seed + 10 + (t == 3), 'twister');
    sr = sensor_realisation(p, 'random');
    sc = lidar_model(pose(6.0, 0.151, 0), bay, p, sr);
    rr(t, :) = sc.range;
end
same = @(a, b) isequal(isnan(a), isnan(b)) && all(a(~isnan(a)) == b(~isnan(b)));
rows(end+1, :) = {'E  same seed: identical scan', 1, double(same(rr(1, :), rr(2, :))), 0};
rows(end+1, :) = {'E  next seed: different scan', 1, double(~same(rr(1, :), rr(3, :))), 0};

%% F. Full docking run (40 ft, worst yaw and articulation) with random errors
run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, ...
             'psi', p.veh.yaw_max, 'gamma', p.veh.articulation_max, ...
             'v0', p.drv.approach_speed, 'L', L40, 'sensors', false);
run.events = struct('type', {'caution', 'stop'}, 'trigger', {'x', 'rear_gap'}, ...
                    'value', {11.0, p.thr.rear_stop});
run = align_start_y0(p, run);
run.sensors = true;
rng(seed + 20, 'twister');
run.sr = sensor_realisation(p, 'random');
out = simulate_run(p, run);
lg = out.log;  S = out.scans;
srt_ = clean(run.sr);
m = p.sim.lid_every;  ns = p.lid.n_time_slots;
nS = numel(S.t);
eF = cell(nS, 1);  bF = eF;  same_valid = true;  n_all = zeros(nS, 1);
for i = 1:nS
    % Rebuild this scan's poses exactly as simulate_run did (mid-slot means).
    kk = S.k(i);
    for j = ns:-1:1
        a = kk - m + (j - 1) * m / ns;  b2 = a + m / ns;
        st = struct('x', 0.5 * (lg.x(a) + lg.x(b2)), 'y', 0.5 * (lg.y(a) + lg.y(b2)), ...
                    'psi', 0.5 * (lg.psi(a) + lg.psi(b2)));
        G(j) = container_geometry(st, run.L, p); %#ok<SAGROW>
    end
    sct = lidar_model(G, bay, p, srt_, S.ang_off(i));
    r = double(S.range(i, :));
    same_valid = same_valid && isequal(~isnan(r), sct.valid);
    v = sct.valid;
    bb = false(size(v));  bb(v) = on_bldg(sct.xy);
    e = r - sct.range;
    eF{i} = e(v & ~bb)';  bF{i} = e(bb)';
    n_all(i) = nnz(v);
end
eF = vertcat(eF{:});  bF = vertcat(bF{:});
% Logged ranges are single precision: allow 1e-5 m.
rows(end+1, :) = {'F  errors never change which samples are valid', 1, double(same_valid), 0};
rows(end+1, :) = {sprintf('F  container: max |err| <= %.1f cm', 100 * wc_cont), 1, double(max(abs(eF)) <= wc_cont + 1e-5), 0};
rows(end+1, :) = {sprintf('F  building: max |err| <= %.1f cm', 100 * wc_bldg), 1, double(max(abs(bF)) <= wc_bldg + 1e-5), 0};
rows(end+1, :) = {'F  every scan >= 1000 valid points', 1, double(all(n_all >= p.lid.min_valid_points)), 0};

%% Print
fprintf('\nStep 4d RPLIDAR error check   (%s)\n', p.version);
fprintf('Seed base %d. Terms: noise N(0,%.0f cm) cut at +-%.0f cm, surface +-%.1f cm (container),\n', ...
        seed, 100 * p.lid.sigma, 100 * p.lid.noise_trunc, 100 * p.lid.surface_var);
fprintf('       mount +-%.0f cm, drift +-%.0f cm, 1 cm output step, grid offset per scan, no heading error.\n', ...
        100 * p.lid.mount_tol, 100 * p.lid.drift_tol);
fprintf('%-46s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 86));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};
    pass = abs(dv) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-46s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 86));
fprintf('\nO4 LiDAR accuracy, still container (%d runs x %d scans; %d container and %d building samples):\n', ...
        Nr, Ns, numel(eCont), numel(eBldg));
fprintf('                                   container   building\n');
fprintf('   Worst case (all at limit)       %6.1f cm   %6.1f cm\n', 100 * wc_cont, 100 * wc_bldg);
fprintf('   RSS 1 sigma (hand)              %6.2f cm   %6.2f cm\n', 100 * s_cont, 100 * s_bldg);
fprintf('   Monte Carlo 1 sigma             %6.2f cm   %6.2f cm\n', 100 * std(eCont), 100 * std(eBldg));
fprintf('   Monte Carlo max |err|           %6.1f cm   %6.1f cm\n', 100 * max(abs(eCont)), 100 * max(abs(eBldg)));
fprintf('   Container |err| 95th / 99.9th   %5.1f / %4.1f cm\n', 100 * pct(95), 100 * pct(99.9));
fprintf('   R3 limit 15 cm -> margin to worst case %.1f cm\n', 100 * (p.req.R3_tol - wc_cont));
fprintf('   For step 5: mean error of the container samples in one scan, 1 sigma %.2f cm\n', 100 * std(mCont));
fprintf('      (hand %.2f cm: the fixed part; noise averages out over %d-%d samples)\n', ...
        100 * sqrt(s_surf^2 + s_mount^2 + s_drift^2), min(nCont), max(nCont));
fprintf('Docking run (seed %d, paint %.0f %%): %d scans, %d container samples, 1 sigma %.2f cm, max |err| %.1f cm\n', ...
        seed + 20, 100 * run.sr.paint_refl, nS, numel(eF), 100 * std(eF), 100 * max(abs(eF)));

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);

subplot(2, 2, 1);                            % container error histogram
edges = -16:0.5:16;  bw = 0.5;
cnt = histc(100 * eCont, edges);
bar(edges(1:end-1) + bw / 2, cnt(1:end-1) / (numel(eCont) * bw), 1, 'FaceColor', [0.6 0.75 0.9], 'EdgeColor', 'none');
hold on;
xx = linspace(-18, 18, 400);
h1 = plot(xx, exp(-xx.^2 / (2 * (100 * s_cont)^2)) / (sqrt(2 * pi) * 100 * s_cont), 'k-', 'LineWidth', 1.2);
yl = [0, 1.15 * max(cnt(1:end-1) / (numel(eCont) * bw))];
h2 = plot(100 * wc_cont * [-1 -1], yl, 'b--');  plot(100 * wc_cont * [1 1], yl, 'b--');
h3 = plot(100 * p.req.R3_tol * [-1 -1], yl, 'r-', 'LineWidth', 1.5);
plot(100 * p.req.R3_tol * [1 1], yl, 'r-', 'LineWidth', 1.5);
hold off;  grid on;  box on;  xlim([-18 18]);  ylim(yl);
xlabel('reading - error-free reading (cm)');  ylabel('probability density (1/cm)');
title(sprintf('Still container: %d container samples', numel(eCont)));
legend([h1 h2 h3], {sprintf('normal, RSS sigma %.2f cm', 100 * s_cont), ...
        sprintf('worst case \\pm%.1f cm', 100 * wc_cont), 'R3 \pm15 cm'}, 'Location', 'northwest');

subplot(2, 2, 2);                            % budget per term
names = {'random', 'surface', 'mount', 'drift', 'rounding'};
wcs = 100 * [p.lid.noise_trunc, p.lid.surface_var, p.lid.mount_tol, p.lid.drift_tol, p.lid.quant / 2];
sgs = 100 * [s_noise, s_surf, s_mount, s_drift, s_quant];
bar([wcs; sgs]');
set(gca, 'XTick', 1:numel(names), 'XTickLabel', names);
grid on;  box on;  ylabel('cm');
title(sprintf('LiDAR budget: worst case %.1f cm, RSS %.2f cm, R3 15 cm', 100 * wc_cont, 100 * s_cont));
legend({'worst case (limit)', '1 sigma'}, 'Location', 'northeast');

subplot(2, 2, 3);                            % per-scan mean error vs rear distance
hold on;
plot(dRear, 100 * mCont, '.', 'Color', [0.3 0.5 0.8], 'MarkerSize', 4);
plot([1 16], 100 * wc_cont * [1 1], 'b--', [1 16], -100 * wc_cont * [1 1], 'b--');
plot([1 16], 100 * p.req.R3_tol * [1 1], 'r-', [1 16], -100 * p.req.R3_tol * [1 1], 'r-', 'LineWidth', 1.5);
hold off;  grid on;  box on;  ylim([-16 16]);
xlabel('rear position x (m)');  ylabel('mean container error in a scan (cm)');
title('Per scan: noise averages out, the fixed part stays');

subplot(2, 2, 4);                            % one scan near the end of the run, close up
i = nS;
sc_a = S.angle + S.ang_off(i);
r = double(S.range(i, :));  v = ~isnan(r);
xy = o + r(v)' .* [cos(sc_a(v))', sin(sc_a(v))'];
kk = S.k(i);
g = container_geometry(struct('x', lg.x(kk), 'y', lg.y(kk), 'psi', lg.psi(kk)), run.L, p);
hold on;
plot([xb, 6], [0 0], 'k-', 'LineWidth', 2);
plot(g.outline(:, 1), g.outline(:, 2), '-', 'Color', [0.6 0.6 0.6]);
plot(xy(:, 1), xy(:, 2), '.', 'Color', [0.85 0.33 0.1], 'MarkerSize', 5);
plot(o(1), o(2), 'r^', 'MarkerFaceColor', 'r');
hold off;  axis equal;  grid on;  box on;  xlim([-0.5 3]);  ylim([-0.3 2.8]);
xlabel('x (m)');  ylabel('y (m)');
title(sprintf('Last scan of the run: rear %.2f m from the platform', lg.x(kk)));

res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S4d_lidar_errors.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 4d check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
