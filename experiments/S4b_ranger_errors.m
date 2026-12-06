% S4b_ranger_errors  Build step 4b check: TF-Luna error terms against the R3 budget.
%   Guide §8 step 4 is "done when a still container gives errors inside the
%   Table 12 budget". This script shows that, and gives the O4 comparison of
%   worst case (all terms at their limit, same sign) vs RSS (root sum of
%   squares of the 1-sigma values) vs Monte Carlo (what the model really does).
%   Inputs: none. Output: PASS/FAIL table, results/S4b_ranger_errors.png;
%   stops with an error if any check fails.
%   Checks:
%     A  per-run draws have the right bounds, mean and spread
%     B  each fixed error term moves the reading by its hand value
%     C  per-frame noise + 1 cm rounding at a fixed gap
%     D  still container, 2,000 random realisations: worst case, RSS, R3
%     E  same seed gives the same run; a new seed gives a new run
%     F  full docking run with random errors: R3 holds on every clean sample

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
p.sens.rng_perfect = false;
bay = bay_geometry(p);
seed = p.runs.seed_base;                    % 4301, assumption A8
L40 = p.veh.container_len_40ft;
pose = @(y) container_geometry(struct('x', 0.5, 'y', y, 'psi', 0, 'gamma', 0), L40, p);
% x = 0.5 m and 40 ft long: the side runs past all four rangers (x 1.0 to 11.0 m).
rows = {};   % {name, expected, model, tol}

%% Hand numbers (all in metres)
s_u = @(a) a / sqrt(3);                     % 1 sigma of uniform on [-a, a]
% Normal N(0, s) cut at +-c and redrawn: sigma_t = s*sqrt(1 - 2k*phi(k)/(2*Phi(k)-1)),
% k = c/s. phi, Phi from erf (base MATLAB, no Statistics Toolbox needed).
k = p.rng.noise_trunc / p.rng.sigma;                       % = 2
phi_k = exp(-k^2 / 2) / sqrt(2 * pi);
Phi2m1 = erf(k / sqrt(2));                                 % = 2*Phi(k) - 1
s_noise = p.rng.sigma * sqrt(1 - 2 * k * phi_k / Phi2m1);  % 2.64 cm
s_quant = s_u(p.rng.quant / 2);                            % 0.29 cm
s_surf  = s_u(p.rng.surface_var);                          % 1.44 cm
s_mount = s_u(p.rng.mount_tol);                            % 0.58 cm
s_drift = s_u(p.rng.drift_tol);                            % 0.58 cm
s_rss   = sqrt(s_noise^2 + s_quant^2 + s_surf^2 + s_mount^2 + s_drift^2);   % 3.13 cm
aim_max = p.rng.needed_reach * (1 / cos(deg2rad(p.rng.aim_tol_deg)) - 1);  % 1.0 mm at 1.7 m
wc      = p.rng.worst_case_err_ca4 + aim_max;              % 11.1 cm

%% A. Per-run draws (20,000 realisations)
M = 20000;
rng(seed, 'twister');
D = struct('mount', zeros(M, p.rng.n), 'aim', zeros(M, p.rng.n), ...
           'drift', zeros(M, p.rng.n), 'surf', zeros(M, p.rng.n), 'paint', zeros(M, 1));
for m = 1:M
    sr = sensor_realisation(p, 'random');
    D.mount(m, :) = sr.rng_mount;  D.aim(m, :) = sr.rng_aim;
    D.drift(m, :) = sr.rng_drift;  D.surf(m, :) = sr.rng_surface;
    D.paint(m) = sr.paint_refl;
end
terms = {'mount', p.rng.mount_tol, 'm'; 'aim', deg2rad(p.rng.aim_tol_deg), 'rad'; ...
         'drift', p.rng.drift_tol, 'm'; 'surf', p.rng.surface_var, 'm'};
for j = 1:size(terms, 1)
    v = D.(terms{j, 1})(:);  a = terms{j, 2};
    rows(end+1, :) = {sprintf('A  %-5s max |draw| <= %.4g %s', terms{j, 1}, a, terms{j, 3}), ...
                      1, double(max(abs(v)) <= a), 0}; %#ok<SAGROW>
    % Standard error of a sample sigma is about sigma/sqrt(2n); 3 % is > 10 of them.
    rows(end+1, :) = {sprintf('A  %-5s sigma / (a/sqrt3)', terms{j, 1}), 1, std(v) / s_u(a), 0.03}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('A  %-5s mean / (a/sqrt3)', terms{j, 1}), 0, mean(v) / s_u(a), 0.03}; %#ok<SAGROW>
end
rows(end+1, :) = {'A  paint inside 12-90 %', 1, double(all(D.paint >= 0.12 & D.paint <= 0.90)), 0};
rows(end+1, :) = {'A  paint mean (uniform: 0.51)', 0.51, mean(D.paint), 0.005};

%% B. One fixed term at a time (nominal run: no noise, no rounding)
% Hand: the reading moves by exactly the term. Beam spread adds < 0.1 mm at 1 m.
base = sensor_realisation(p, 'nominal');
cases = {'rng_mount',   +0.010, 1.0, 1.010;     % face 1 cm behind the wall line
         'rng_drift',   -0.010, 1.0, 0.990;
         'rng_surface', +0.025, 1.0, 1.025};
for j = 1:size(cases, 1)
    sr = base;  sr.(cases{j, 1})(:) = cases{j, 2};
    rd = ranger_model(pose(cases{j, 3}), bay, p, sr);
    rows(end+1, :) = {sprintf('B  %s %+.3f m at 1.0 m: reading', cases{j, 1}, cases{j, 2}), ...
                      cases{j, 4}, rd.range(1), 2e-4}; %#ok<SAGROW>
end
% Aim 2 deg at 1.7 m: the beam meets the side 1.7/cos(2 deg) = 1.70104 m away.
% (The outer rays at 1 and 3 deg shift the weighted mean by ~0.1 mm more.)
sr = base;  sr.rng_aim(:) = deg2rad(2);
rd = ranger_model(pose(1.7), bay, p, sr);
rows(end+1, :) = {'B  aim 2 deg at 1.7 m: reading', 1.7 / cos(deg2rad(2)), rd.range(1), 3e-4};
% Clamp uses the MEASURED distance: true 0.21 m, face 2 cm forward -> 0.19 m -> 0.20 clamped.
sr = base;  sr.rng_mount(:) = -0.02;
rd = ranger_model(pose(0.21), bay, p, sr);
rows(end+1, :) = {'B  true 0.21, mount -2 cm: clamped (2)', 2, rd.status(1), 0};

%% C. Per-frame noise and rounding, fixed gap, no fixed terms
% Hand: error sigma = sqrt(s_noise^2 + s_quant^2) = 2.65 cm; |error| <= 6.5 cm;
% every output a whole number of cm. Gap 1.003 m so rounding is not degenerate.
F = 20000;  y = 1.003;
sr = base;  sr.rng_errors_on = true;
g = pose(y);
eC = zeros(F, p.rng.n);  rC = eC;
rng(seed + 1, 'twister');
for f = 1:F
    rd = ranger_model(g, bay, p, sr);
    rC(f, :) = rd.range;  eC(f, :) = rd.range - y;
end
eC = eC(:);  rC = rC(:);
rows(end+1, :) = {'C  outputs on the 1 cm grid', 1, double(all(abs(100 * rC - round(100 * rC)) < 1e-9)), 0};
rows(end+1, :) = {'C  max |err| <= 6 + 0.5 cm', 1, double(max(abs(eC)) <= p.rng.noise_trunc + p.rng.quant / 2 + 1e-9), 0};
rows(end+1, :) = {'C  sigma (m), hand sqrt(2.64^2+0.29^2) cm', sqrt(s_noise^2 + s_quant^2), std(eC), 0.03 * sqrt(s_noise^2 + s_quant^2)};
rows(end+1, :) = {'C  mean (m)', 0, mean(eC), 0.001};

%% D. Still container, random realisations (the O4 accuracy result)
% Each realisation: new paint, mounting, aim, drift, surface; gap uniform in
% 0.3-1.7 m (above the clamp, up to the needed reach); 20 frames.
Nr = 2000;  Nf = 20;
rng(seed + 2, 'twister');
eD = NaN(Nr * Nf, p.rng.n);  yD = NaN(Nr * Nf, 1);  vD = false(Nr * Nf, p.rng.n);
eBias = NaN(Nr, p.rng.n);  eAvg4 = NaN(Nr, p.rng.n);
q = 0;
for m = 1:Nr
    sr = sensor_realisation(p, 'random');
    y = 0.3 + 1.4 * rand;
    g = pose(y);
    em = NaN(Nf, p.rng.n);
    for f = 1:Nf
        rd = ranger_model(g, bay, p, sr);
        q = q + 1;
        eD(q, :) = rd.range - y;  yD(q) = y;  vD(q, :) = rd.valid;
        em(f, :) = rd.range - y;
    end
    eBias(m, :) = mean(em, 1);              % ~ the fixed part of the error in this run
    eAvg4(m, :) = mean(em(1:4, :), 1);      % what the monitor's N = 4 average will see
end
e_all = eD(:);
srt = sort(abs(e_all));
pct = @(pc) srt(max(1, ceil(pc / 100 * numel(srt))));      % percentile of |error|
rows(end+1, :) = {'D  all readings valid (0.3-1.7 m)', 1, double(all(vD(:))), 0};
rows(end+1, :) = {sprintf('D  max |err| <= worst case %.1f cm', 100 * wc), 1, double(max(abs(e_all)) <= wc + 1e-9), 0};
rows(end+1, :) = {'D  sigma (m) vs RSS hand 3.13 cm', s_rss, std(e_all), 0.03 * s_rss};
rows(end+1, :) = {'D  mean (m)', 0, mean(e_all), 0.002};
rows(end+1, :) = {'D  R3: share of |err| > 15 cm', 0, mean(abs(e_all) > p.req.R3_tol), 0};

%% E. Reproducibility
rr = NaN(3, 10 * p.rng.n);
for t = 1:3
    rng(seed + 10 + (t == 3), 'twister');   % runs 1 and 2 same seed, run 3 next seed
    sr = sensor_realisation(p, 'random');
    tmp = NaN(10, p.rng.n);
    for f = 1:10
        rd = ranger_model(pose(1.0), bay, p, sr);  tmp(f, :) = rd.range;
    end
    rr(t, :) = tmp(:)';
end
rows(end+1, :) = {'E  same seed: identical readings', 1, double(isequal(rr(1, :), rr(2, :))), 0};
rows(end+1, :) = {'E  next seed: different readings', 1, double(~isequal(rr(1, :), rr(3, :))), 0};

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
pr = p;  pr.sens.lid_perfect = true;        % LiDAR stays perfect until step 4c
out = simulate_run(pr, run);
lg = out.log;
truth = lg.lat_gap_rng;
W = p.veh.container_width;
x_rear = lg.x;  x_front = lg.x + run.L * cos(lg.psi);  span = W * sin(lg.psi);
d_iv = @(x, a, b) max(max(a - x, x - b), 0);
d_end = min(d_iv(p.rng.x, x_rear - span, x_rear), d_iv(p.rng.x, x_front - span, x_front));
R = p.rng.range_max * sqrt(run.sr.paint_refl / p.rng.refl_ref);   % reach for this paint
band = wc + 0.01;                           % keep clear of the limits by the worst error
clean = ~isnan(truth) & d_end > 0.05 & truth >= p.rng.range_min + band & truth <= R - band;
eF = lg.rng_range(clean) - truth(clean);
rows(end+1, :) = {'F  clean samples all valid', 1, double(all(lg.rng_valid(clean))), 0};
rows(end+1, :) = {sprintf('F  max |err| <= worst case %.1f cm', 100 * wc), 1, double(max(abs(eF)) <= wc + 1e-9), 0};

%% Print
fprintf('\nStep 4b TF-Luna error check   (%s)\n', p.version);
fprintf('Seed base %d. Terms: noise N(0,%.0f cm) cut at +-%.0f cm, surface +-%.1f cm, mount +-%.0f cm,\n', ...
        seed, 100 * p.rng.sigma, 100 * p.rng.noise_trunc, 100 * p.rng.surface_var, 100 * p.rng.mount_tol);
fprintf('       drift +-%.0f cm, aim +-%.0f deg, 1 cm output step.\n', 100 * p.rng.drift_tol, p.rng.aim_tol_deg);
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
fprintf('\nO4 ranger accuracy, still container (%d runs x %d frames x %d rangers = %d readings):\n', ...
        Nr, Nf, p.rng.n, numel(e_all));
fprintf('   Worst case (all terms at limit, same sign) %5.1f cm\n', 100 * wc);
fprintf('   RSS 1 sigma (hand)                         %5.2f cm   -> 3 sigma %5.1f cm\n', 100 * s_rss, 300 * s_rss);
fprintf('   Monte Carlo 1 sigma                        %5.2f cm\n', 100 * std(e_all));
fprintf('   Monte Carlo |err| 95th / 99.9th / max      %5.1f / %5.1f / %5.1f cm\n', ...
        100 * pct(95), 100 * pct(99.9), 100 * max(abs(e_all)));
fprintf('   R3 limit                                   %5.1f cm  -> margin to worst case %4.1f cm\n', ...
        100 * p.req.R3_tol, 100 * (p.req.R3_tol - wc));
fprintf('   For step 5: fixed part of the error, 1 sigma  %4.2f cm (hand %4.2f)\n', ...
        100 * sqrt(s_surf^2 + s_mount^2 + s_drift^2), 100 * sqrt(s_surf^2 + s_mount^2 + s_drift^2));
fprintf('               mean of %d frames, 1 sigma        %4.2f cm (hand %4.2f: fixed part + noise/sqrt(%d))\n', ...
        Nf, 100 * std(eBias(:)), 100 * sqrt(s_surf^2 + s_mount^2 + s_drift^2 + (s_noise^2 + s_quant^2) / Nf), Nf);
fprintf('               after N = 4 averaging, 1 sigma    %4.2f cm (hand %4.2f)\n', ...
        100 * std(eAvg4(:)), 100 * sqrt((s_noise^2 + s_quant^2) / 4 + s_surf^2 + s_mount^2 + s_drift^2));
fprintf('Docking run (seed %d, paint %.0f %%): %d clean samples, 1 sigma %.2f cm, max |err| %.1f cm\n', ...
        seed + 20, 100 * run.sr.paint_refl, numel(eF), 100 * std(eF), 100 * max(abs(eF)));

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);

subplot(2, 2, 1);                            % error histogram, still container
edges = -16:0.5:16;
cnt = histc(100 * e_all, edges);
bw = edges(2) - edges(1);
bar(edges(1:end-1) + bw / 2, cnt(1:end-1) / (numel(e_all) * bw), 1, ...
    'FaceColor', [0.6 0.75 0.9], 'EdgeColor', 'none');
hold on;
xx = linspace(-18, 18, 400);
h1 = plot(xx, exp(-xx.^2 / (2 * (100 * s_rss)^2)) / (sqrt(2 * pi) * 100 * s_rss), 'k-', 'LineWidth', 1.2);
yl = [0, 1.15 * max(cnt(1:end-1) / (numel(e_all) * bw))];
h2 = plot(100 * wc * [-1 -1], yl, 'b--');  plot(100 * wc * [1 1], yl, 'b--');
h3 = plot(100 * p.req.R3_tol * [-1 -1], yl, 'r-', 'LineWidth', 1.5);
plot(100 * p.req.R3_tol * [1 1], yl, 'r-', 'LineWidth', 1.5);
hold off;  grid on;  box on;  xlim([-18 18]);  ylim(yl);
xlabel('reading - true gap (cm)');  ylabel('probability density (1/cm)');
title(sprintf('Still container: %d readings', numel(e_all)));
legend([h1 h2 h3], {sprintf('normal, RSS sigma %.2f cm', 100 * s_rss), ...
        sprintf('worst case \\pm%.1f cm', 100 * wc), 'R3 \\pm15 cm'}, 'Location', 'northwest');

subplot(2, 2, 2);                            % error budget per term
names = {'random', 'surface', 'mount', 'drift', 'rounding', 'aim'};
wcs = 100 * [p.rng.noise_trunc, p.rng.surface_var, p.rng.mount_tol, p.rng.drift_tol, p.rng.quant / 2, aim_max];
sgs = 100 * [s_noise, s_surf, s_mount, s_drift, s_quant, NaN];
bar([wcs; sgs]');
set(gca, 'XTick', 1:numel(names), 'XTickLabel', names);
grid on;  box on;
ylabel('cm');
title(sprintf('Budget: worst case sum %.1f cm, RSS %.2f cm, R3 15 cm', 100 * wc, 100 * s_rss));
legend({'worst case (limit)', '1 sigma'}, 'Location', 'northeast');

subplot(2, 2, 3);                            % error against gap
idx = 1:25:numel(yD);
hold on;
plot(yD(idx), 100 * eD(idx, 1), '.', 'Color', [0.3 0.5 0.8], 'MarkerSize', 3);
plot([0.3 1.7], 100 * wc * [1 1], 'b--', [0.3 1.7], -100 * wc * [1 1], 'b--');
plot([0.3 1.7], 100 * p.req.R3_tol * [1 1], 'r-', [0.3 1.7], -100 * p.req.R3_tol * [1 1], 'r-', 'LineWidth', 1.5);
hold off;  grid on;  box on;  ylim([-16 16]);
xlabel('true gap (m)');  ylabel('L1 error (cm)');
title('Still container: error does not grow with gap');

subplot(2, 2, 4);                            % docking run error over time
rc = [0 0.45 0.74; 0.85 0.33 0.10; 0.93 0.69 0.13; 0.49 0.18 0.56];
E = 100 * (lg.rng_range - truth);  E(~clean) = NaN;
hold on;
for i = 1:p.rng.n
    plot(lg.t, E(:, i), '.', 'Color', rc(i, :), 'MarkerSize', 3);
end
plot(lg.t([1 end]), 100 * p.req.R3_tol * [1 1], 'r-', lg.t([1 end]), -100 * p.req.R3_tol * [1 1], 'r-', 'LineWidth', 1.5);
hold off;  grid on;  box on;  ylim([-16 16]);
xlabel('t (s)');  ylabel('reading - truth (cm)');
title(sprintf('Docking run, paint %.0f %% (L1 gap < %.2f m: too near the clamp, not scored)', ...
              100 * run.sr.paint_refl, p.rng.range_min + band));
legend({'L1', 'L2', 'L3', 'L4', 'R3 \pm15 cm'}, 'Location', 'southwest');

res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S4b_ranger_errors.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 4b check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
