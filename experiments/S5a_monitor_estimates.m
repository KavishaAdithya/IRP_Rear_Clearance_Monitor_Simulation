% S5a_monitor_estimates  Build step 5a: the monitor's measuring part (open loop).
%   Filtering (CA2 §6.9) and gap estimates from sensor readings only:
%     rangers: mean of the valid frames among the last N = 4 (A30)
%     LiDAR:   median (3 points, A6) -> wall mask (A28) -> clusters (A29, >= 5
%              points) -> split at corners (A31) -> rear-face line fit ->
%              rear gap, rear corner gap "a" and yaw
%   Nothing feeds back to the driver yet; the warning logic is step 5b.
%   Checks:
%     A  hand tests of the averaging and the median filter
%     B  perfect sensors, still container: estimates equal the truth (hand
%        number for the corner sampling error)
%     C  realistic sensors, still container, random realisations: errors
%        inside R3; ranger averaging cuts the random part by sqrt(4)
%     D  realistic docking run: every estimate inside R3 against the truth at
%        the moment it was measured; age of the LiDAR estimate
%     E  the replay is repeatable
%   Output: printed tables, results/S5a_monitor_estimates.png. Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
bay = bay_geometry(p);
seed = p.runs.seed_base;
L20 = p.veh.container_len_20ft;  L40 = p.veh.container_len_40ft;
R3 = p.req.R3_tol;
rows = {};
yes = @(c) double(logical(c));
pose = @(x, lat, psi, L) container_geometry(struct('x', x, ...
          'y', lat - min(0, L * sin(psi)), 'psi', psi, 'gamma', 0), L, p);

%% A. Hand tests
mon = monitor_init(p);
fr = [1.00, 1.02, NaN, 1.04];                 % frame 3 invalid (L1 only)
for j = 1:4
    [mon, rf] = preprocess('rng', mon, [fr(j), 1, 1, 1], [~isnan(fr(j)), true, true, true], p);
end
rows(end+1, :) = {'A  ranger mean of valid frames (1.00,1.02,-,1.04)', 1.02, rf.gap(1), 1e-12};
rows(end+1, :) = {'A  frames used', 3, rf.n_used(1), 0};
for j = 1:4
    [mon, rf] = preprocess('rng', mon, NaN(1, 4), false(1, 4), p);
end
rows(end+1, :) = {'A  4 invalid frames -> unavailable', 1, yes(all(isnan(rf.gap))), 0};
[mon, rf] = preprocess('rng', mon, [0.80, 1, 1, 1], true(1, 4), p);
rows(end+1, :) = {'A  first valid frame after loss is used', 0.80, rf.gap(1), 1e-12};

% Median, window 3, circular, NaN ignored. Hand values:
%   [1 5 2 NaN 3 3 3] -> i1 med(3,1,5)=3, i2 med(1,5,2)=2, i3 edge (5,2): keeps 2,
%   i4 NaN stays NaN, i5 edge (3,3): keeps 3, i6 3, i7 med(3,3,1)=3
th = (0:6) * 0.01;  r7 = [1 5 2 NaN 3 3 3];
q = p;  q.lid.x = 0;  q.lid.y = 10;  q.site.platform_x = -100;  q.proc.lid_cluster_min = 1;
q.proc.lid_corner_tol = 100;  q.proc.lid_split = 100;  q.proc.lid_face_tol = 100;  % filter only
lp = preprocess('lid', r7, th, zeros(1, 7), q);
[~, o] = sort(atan2(lp.xy(:, 2) - 10, lp.xy(:, 1)));      % back to angle order
r_med = sqrt(sum((lp.xy(o, :) - [0, 10]).^2, 2))';
rows(end+1, :) = {'A  median filter (hand: 3 2 2 3 3 3)', 0, max(abs(r_med - [3 2 2 3 3 3])), 1e-12};

%% B. Perfect sensors, still container
p0 = p;  p0.sens.lid_perfect = true;  p0.sens.rng_perfect = true;
xs = [0.5, 1, 2, 4, 8, 12, 16];  yaws = [-3, 0, 3];  Ls = [L20, L40];
eB = [];                                     % [rear, corner, yaw_deg]
okB = true;
for L = Ls, for xr = xs, for yd = yaws
    g = pose(xr, p.dock.clearance, deg2rad(yd), L);
    if g.rear_gap <= 0, continue; end
    sc = lidar_model(g, bay, p0);
    e = estimate_gaps([], preprocess('lid', sc.range, sc.angle, sc.t_offset, p0), p0);
    okB = okB && e.lid_ok;
    eB(end+1, :) = [e.rear_gap - g.rear_gap, e.corner_gap - g.rear_near(2), rad2deg(e.psi) - yd]; %#ok<AGROW>
end, end, end
% Hand: x_r = 16, yaw 0, gap 0.151. Corner seen from the post (0, 0.30) at
% atan2(-0.149, 16) = -0.5335 deg. Samples every 0.1125 deg: -0.5625 deg
% passes below the corner, so the first face sample is at -0.45 deg:
% y = 0.30 - 16 tan(0.45 deg) = 0.17433 m, i.e. 2.33 cm above the corner.
hand_c = p.lid.y - 16 * tand(4 * p.lid.ang_res_deg) - p.dock.clearance;
g = pose(16, p.dock.clearance, 0, L20);
e = estimate_gaps([], preprocess('lid', lidar_model(g, bay, p0).range, ...
        (0:p.lid.points_per_scan-1) * deg2rad(p.lid.ang_res_deg), zeros(1, p.lid.points_per_scan), p0), p0);
rows(end+1, :) = {'B  LiDAR finds the rear face at every pose', 1, yes(okB), 0};
rows(end+1, :) = {'B  corner error at x_r 16 m, yaw 0 (hand)', hand_c, e.corner_gap - p.dock.clearance, 1e-4};
rows(end+1, :) = {'B  max |rear gap error| <= 5 mm', 1, yes(max(abs(eB(:, 1))) <= 0.005), 0};
% Corner: the first face sample lies up to one sample step above the corner
% (reads high); at yaw < 0 the near side next to the corner lies on the face
% line and can read a few mm low. Limit: the S4e "seen" rule, 7 cm.
rows(end+1, :) = {'B  max |corner error| <= 7 cm (S4e seen rule)', 1, ...
                  yes(max(abs(eB(:, 2))) <= p.cov.seen_tol), 0};
% Yaw only feeds the gap predicted at a ranger (CA2 §7.3): 0.2 deg moves it by
% 11 m x tan(0.2 deg) = 3.8 cm at most, against the 30 cm Layer 3 limit.
% Step 9.0 (D20, A31): the 5 cm face tolerance takes in up to 8 near-side points
% at the corner when the post is very close (40 ft, x_r 0.5 m, yaw -3 deg:
% 0.19 deg, was 0.09 deg with 3.5 cm; corner changes by < 0.1 cm). Limit
% raised from 0.1 to 0.2 deg for that pose; yaw < 0 is outside the O6 draws (A47).
rows(end+1, :) = {'B  max |yaw error| <= 0.2 deg', 1, yes(max(abs(eB(:, 3))) <= 0.2), 0};

%% C. Realistic sensors, still container, random realisations
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;
Nr = 100;
eC = [];                                     % [rear, corner, yaw_deg]
okC = true;
rng(seed + 50, 'twister');
for xr = [1, 8, 16], for yd = yaws
    g = pose(xr, p.dock.clearance, deg2rad(yd), L40);
    for i = 1:Nr
        sr = sensor_realisation(p1, 'random');
        sc = lidar_model(g, bay, p1, sr);
        e = estimate_gaps([], preprocess('lid', sc.range, sc.angle, sc.t_offset, p1), p1);
        okC = okC && e.lid_ok;
        eC(end+1, :) = [e.rear_gap - g.rear_gap, e.corner_gap - g.rear_near(2), rad2deg(e.psi) - yd]; %#ok<AGROW>
    end
end, end
rows(end+1, :) = {'C  LiDAR finds the rear face in every scan', 1, yes(okC), 0};
rows(end+1, :) = {'C  max |rear gap error| <= R3', 1, yes(max(abs(eC(:, 1))) <= R3), 0};
rows(end+1, :) = {'C  max |corner gap error| <= R3', 1, yes(max(abs(eC(:, 2))) <= R3), 0};

% Rangers: 40 ft beside all four rangers, gaps 0.5 / 1.0 / 1.5 m, 40 frames.
% The random part of the filtered gap should be sigma_eff / sqrt(4). Hand:
% N(0, 3 cm) cut at +-2 sigma has sigma_eff = 3 * sqrt(1 - 4 phi(2)/(2 Phi(2)-1))
% = 2.64 cm; the 1 cm rounding adds 1/12 cm^2 -> 2.655 cm; / 2 = 1.33 cm.
phi2 = exp(-2) / sqrt(2 * pi);  Phi2 = 0.5 * (1 + erf(2 / sqrt(2)));
s_eff = p.rng.sigma * sqrt(1 - 2 * 2 * phi2 / (2 * Phi2 - 1));
s_hand = sqrt(s_eff^2 + p.rng.quant^2 / 12) / sqrt(p.proc.rng_avg_N);
nf = 40;  eR = [];  dR = [];
rng(seed + 51, 'twister');
for lat = [0.5, 1.0, 1.5]
    g = pose(0.5, lat, 0, L40);
    for i = 1:Nr
        sr = sensor_realisation(p1, 'random');
        mon = monitor_init(p1);  G = NaN(nf, 4);
        for j = 1:nf
            rd = ranger_model(g, bay, p1, sr);
            [mon, rf] = preprocess('rng', mon, rd.range, rd.valid, p1);
            G(j, :) = rf.gap;
        end
        G = G(p.proc.rng_avg_N:end, :);              % full windows only
        eR = [eR; G(:) - repmat(g.lat_gap_rng(:), size(G, 1), 1)];  %#ok<AGROW>
        dR = [dR; reshape(G - mean(G, 1), [], 1)];                    %#ok<AGROW>
    end
end
rows(end+1, :) = {'C  ranger filtered |error| <= CA4 worst case 11 cm', 1, ...
                  yes(max(abs(eR)) <= p.rng.worst_case_err_ca4 + 1e-9), 0};
rows(end+1, :) = {'C  ranger filtered random 1 sigma (hand) [m]', s_hand, std(dR), 0.15 * s_hand};

%% D. Realistic docking run (40 ft, worst yaw and articulation), replayed
run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, ...
             'psi', p.veh.yaw_max, 'gamma', p.veh.articulation_max, ...
             'v0', p.drv.approach_speed, 'L', L40, 'sensors', false);
run.events = struct('type', {'caution', 'stop'}, 'trigger', {'x', 'rear_gap'}, ...
                    'value', {11.0, p.thr.rear_stop});
run = align_start_y0(p1, run);
run.sensors = true;
rng(seed + 20, 'twister');
run.sr = sensor_realisation(p1, 'random');
out = simulate_run(p1, run);
E = monitor_replay(out, p1);
lg = out.log;

% Truth at the moment each LiDAR estimate was measured (mean sample time).
tm = E.scan_t + E.t_meas;
xm = interp1(lg.t, lg.x, tm);  ym = interp1(lg.t, lg.y, tm);
T_rear = NaN(size(tm));  T_a = T_rear;
for s = 1:numel(tm)
    gm = container_geometry(struct('x', xm(s), 'y', ym(s), 'psi', run.psi), run.L, p1);
    T_rear(s) = gm.rear_gap;  T_a(s) = gm.rear_near(2) - p.site.wall_y;
end
eDr = E.rear_gap - T_rear;  eDa = E.corner_gap - T_a;
eDy = rad2deg(E.psi - run.psi);
age = -E.t_meas;
lagD = E.rear_gap - lg.rear_gap(E.scan_k);   % against the truth at delivery
% Rangers: filtered gap vs truth at the same step, where the truth is in reach.
% The truth is taken on the beam centre line. Where the slanted rear face is
% inside the 2 deg beam, the true gap changes by up to ~50 cm across the spot
% and the ranger returns the nearest part of it. Accuracy (R3) is judged where
% the true gap changes by <= 1 cm across the spot (one face); the other
% readings are reported and must never read more than R3 ABOVE the truth
% (reading low = warning earlier, the safe side).
T_r = lg.lat_gap_rng;
spread = zeros(size(T_r));
for k = 1:numel(lg.t)
    st = struct('x', lg.x(k), 'y', lg.y(k), 'psi', lg.psi(k));
    h = max(T_r(k, :), 0) * tan(p.rng.beam / 2);  h(isnan(h)) = 0;
    qm = p1;  qm.rng.x = p.rng.x - h;  gm = container_geometry(st, run.L, qm);
    qp = p1;  qp.rng.x = p.rng.x + h;  gp = container_geometry(st, run.L, qp);
    spread(k, :) = abs(gp.lat_gap_rng - gm.lat_gap_rng);
end
spread(isnan(spread)) = Inf;                 % spot runs off the container end
use0 = ~isnan(T_r) & T_r <= p.rng.needed_reach & ~isnan(E.rng_gap);
use = use0 & spread <= 0.01;
edge = use0 & ~use;
eDg = E.rng_gap(use) - T_r(use);
eDe = E.rng_gap(edge) - T_r(edge);
rows(end+1, :) = {'D  LiDAR finds the rear face in every scan', 1, yes(all(E.lid_ok)), 0};
rows(end+1, :) = {'D  max |rear gap error| <= R3', 1, yes(max(abs(eDr)) <= R3), 0};
rows(end+1, :) = {'D  max |corner gap error| <= R3', 1, yes(max(abs(eDa)) <= R3), 0};
rows(end+1, :) = {'D  max |ranger gap error| <= R3 (beam on one face)', 1, yes(max(abs(eDg)) <= R3), 0};
rows(end+1, :) = {'D  face in beam: never reads > R3 above truth', 1, yes(isempty(eDe) || max(eDe) <= R3), 0};
rows(end+1, :) = {'D  rear-face age 25-75 ms (D5 sweep window)', 1, ...
                  yes(min(age) >= 0.025 && max(age) <= 0.075), 0};

%% E. Repeatable
E2 = monitor_replay(out, p1);
same = isequaln(E.rear_gap, E2.rear_gap) && isequaln(E.rng_gap, E2.rng_gap);
rows(end+1, :) = {'E  replay gives identical estimates', 1, yes(same), 0};

%% Print
fprintf('\nStep 5a monitor estimates   (%s)\n', p.version);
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
cm = @(v) 100 * v;
fprintf('\nEstimate errors (cm; yaw in deg)            rear gap        corner gap      yaw\n');
fprintf('                                            mean  max|e|    mean  max|e|   mean  max|e|\n');
pr = @(nm, M) fprintf('%-42s %5.2f %6.2f   %5.2f %6.2f   %5.2f %5.2f\n', nm, ...
     cm(mean(M(:,1))), cm(max(abs(M(:,1)))), cm(mean(M(:,2))), cm(max(abs(M(:,2)))), ...
     mean(M(:,3)), max(abs(M(:,3))));
pr(sprintf('B perfect, still (%d poses)', size(eB, 1)), eB);
pr(sprintf('C realistic, still (%d scans)', size(eC, 1)), eC);
pr(sprintf('D docking run (%d scans)', numel(eDr)), [eDr, eDa, eDy]);
fprintf('Rangers, filtered: still %d windows max|e| %.1f cm, random 1 sigma %.2f cm (hand %.2f);\n', ...
        numel(eR), cm(max(abs(eR))), cm(std(dR)), cm(s_hand));
fprintf('                   docking run %d values max|e| %.1f cm, mean %.2f cm\n', ...
        numel(eDg), cm(max(abs(eDg))), cm(mean(eDg)));
fprintf('                   slanted end in the beam: %d values, error %.1f to %+.1f cm (reads low = earlier warning)\n', ...
        numel(eDe), cm(min([eDe; 0])), cm(max([eDe; 0])));
fprintf('LiDAR age at delivery: %.0f-%.0f ms (mean %.0f ms). Rear gap vs truth AT DELIVERY:\n', ...
        1000 * min(age), 1000 * max(age), 1000 * mean(age));
fprintf('   max %.1f cm, mean %.1f cm (the container moved on: latency, counted in R1, not R3)\n', ...
        cm(max(lagD)), cm(mean(lagD)));
fprintf('Run: f = %.4f, %d steps, %d scans, end %s, final rear gap %.3f m\n', ...
        out.f, numel(lg.t), numel(E.scan_t), out.reason, lg.rear_gap(end));

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);
subplot(2, 2, 1);
plot(lg.t, lg.rear_gap, 'k-', E.scan_t, E.rear_gap, 'r.', 'MarkerSize', 6);
grid on;  box on;  xlabel('t (s)');  ylabel('rear gap (m)');
legend({'truth', 'monitor (LiDAR, per scan)'}, 'Location', 'northeast');
title('Docking run: rear gap');
subplot(2, 2, 2);
plot(E.scan_t, cm(eDr), 'r.', E.scan_t, cm(eDa), 'b.', 'MarkerSize', 6);  hold on;
plot(lg.t([1 end]), cm(R3) * [1 1], 'k--', lg.t([1 end]), -cm(R3) * [1 1], 'k--');  hold off;
grid on;  box on;  ylim([-16 16]);  xlabel('t (s)');  ylabel('error (cm)');
legend({'rear gap', 'corner gap', 'R3 \pm15 cm'}, 'Location', 'southwest');
title('LiDAR estimate - truth at measurement time');
subplot(2, 2, 3);
cols = lines(4);  hold on;
for i = 1:4
    plot(lg.t, T_r(:, i), '-', 'Color', cols(i, :));
    plot(lg.t, E.rng_gap(:, i), '.', 'Color', cols(i, :), 'MarkerSize', 3);
end
hold off;  grid on;  box on;  ylim([0 2]);  xlabel('t (s)');  ylabel('lateral gap (m)');
title('Rangers L1-L4: truth (line), filtered (dots)');
subplot(2, 2, 4);
edges = -15:0.5:15;  c1 = histc(cm(eR), edges);  c2 = histc(cm(eDg), edges);
bar(edges, [c1(:) / numel(eR), c2(:) / numel(eDg)], 1);
grid on;  box on;  xlim([-15 15]);
xlabel('filtered ranger error (cm)');  ylabel('fraction');
legend({'still container', 'docking run'}, 'Location', 'northwest');
title(sprintf('Ranger, N = 4 average: random 1 sigma %.2f cm', cm(std(dR))));

res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S5a_monitor_estimates.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 5a check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
