% S4c_lidar_physics  Build step 4c check: RPLIDAR S3 reach, building and scan timing.
%   No random error yet (step 4d), so every result can be checked against a hand
%   number from the S3 datasheet and CA2 §6.5.
%   Inputs: none. Output: PASS/FAIL table, results/S4c_lidar_physics.png; stops
%   with an error if any check fails.
%   Checks:
%     A  empty bay: building seen where the hand numbers say (incl. 50 % building, S4)
%     B  reach against paint along one ray: 15 m at 10 %, 16.4 m at 12 %, 40 m limit
%     C  40 ft container at the farthest position (CA2 §6.5): rear-face points
%     D  rotation timing: sample times, and the lag of a moving container
%     E  timing phase (S6): scans delivered on the chosen step
%     F  full docking run: points per scan against the Table 16 floor (1,000)
%     G  step 3 still exact (perfect flag)

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
p.sens.lid_perfect = false;                 % this script tests the realistic LiDAR
bay = bay_geometry(p);
sr = sensor_realisation(p, 'nominal');      % paint 12 %
L40 = p.veh.container_len_40ft;
o = [p.lid.x, p.lid.y];                     % (0, 0.30)
xb = p.site.building_x_back;  W = p.veh.container_width;
dstep = p.lid.ang_res_deg;                  % 0.1125 deg
pose = @(x, y, psi) container_geometry(struct('x', x, 'y', y, 'psi', psi, 'gamma', 0), L40, p);
far_away = pose(1000, 0.151, 0);            % no container in the bay
% Number of grid angles (k * 0.1125 deg) in [a, b] degrees, a < b, may wrap through 0.
n_grid = @(a, b) floor(b / dstep) - ceil(a / dstep) + 1;
% A point lies on the building if it is on the wall line or the back face. Scans
% stored by simulate_run are single precision (~1 um at 20 m), hence 0.1 mm.
on_bldg = @(xy) abs(xy(:, 2) - p.site.wall_y) < 1e-4 | abs(xy(:, 1) - xb) < 1e-4;
rows = {};   % {name, expected, model, tol}

%% A. Empty bay: what the LiDAR sees of the building alone
% Hand:
%  * Straight back (180 deg) hits the back face square-on at 2.74 m.
%  * The back face runs from (xb, 2.74) to (xb, 0): angles 138.3 to 186.3 deg.
%    Worst point is the far corner, 3.67 m at 41.7 deg: signal is 12x the floor.
%  * Along the wall the beam grazes: cos(inc) = 0.30 / r, so the signal is
%    0.10 * 0.30 / r^3. It falls to the floor 0.10/15^2 at
%    r* = (0.03 / 4.444e-4)^(1/3) = 4.07 m, i.e. wall x up to +4.06 m.
%  * So the valid points are one arc from 138.3 deg to 360 - asin(0.3/4.07) = 355.8 deg.
sc = lidar_model(far_away, bay, p, sr);
th_a = rad2deg(atan2(p.site.platform_y_range(2) - o(2), xb - o(1)));     % 138.3 deg
r_star = (p.site.building_refl * o(2) / p.lid.sig_ref)^(1/3);           % 4.07 m
th_b = 360 - rad2deg(asin(o(2) / r_star));                              % 355.8 deg
n_hand = n_grid(th_a, th_b);
rows(end+1, :) = {'A  straight back: back face at 2.74 m', abs(xb), sc.range(p.lid.points_per_scan / 2 + 1), 1e-9};
rows(end+1, :) = {'A  valid points, empty bay (hand count)', n_hand, nnz(sc.valid), 2};
x_wall = max(sc.xy(abs(sc.xy(:, 2)) < 1e-9, 1));
x_hand = sqrt(r_star^2 - o(2)^2);
% At 4 m the beam meets the wall at ~4 deg, so one 0.1125 deg step moves the
% hit point ~0.11 m along the wall: tolerance 0.15 m.
rows(end+1, :) = {'A  farthest wall point seen (m), hand 4.06', x_hand, x_wall, 0.15};
a_deg = rad2deg(sc.angle);
open_bay = a_deg > 0.5 & a_deg < th_a - 0.5;
rows(end+1, :) = {'A  no points into the open bay', 0, nnz(sc.valid(open_bay)), 0};
rows(end+1, :) = {'A  empty bay >= 1000 points (Table 16)', 1, double(nnz(sc.valid) >= p.lid.min_valid_points), 0};
% Sensitivity S4: a 50 % building is seen much further along the wall.
p50 = p;  p50.site.building_refl = 0.50;
sc50 = lidar_model(far_away, bay_geometry(p50), p50, sr);
r50 = (0.50 * o(2) / p.lid.sig_ref)^(1/3);                              % 6.96 m
rows(end+1, :) = {'A  50 % building: valid points (hand)', n_grid(th_a, 360 - rad2deg(asin(o(2) / r50))), nnz(sc50.valid), 2};

%% B. Reach against paint along the 0 deg ray (square-on to a rear face)
% Container yaw 0, near rear corner at y = 0.151, so the rear face covers
% y = 0.151-2.589 and the 0 deg ray (y = 0.30) meets it square-on at x = d.
% Hand: reach = 15 * sqrt(rho / 0.10), but never beyond the 40 m limit.
for rho = [0.10, 0.12, 0.50, 0.90]
    s2 = sr;  s2.paint_refl = rho;
    R = min(p.lid.range_at_10pct * sqrt(rho / p.lid.refl_ref), p.lid.dist_limit_max);
    for dd = [-0.05, 0.05]
        s0 = lidar_model(pose(R + dd, 0.151, 0), bay, p, s2);
        rows(end+1, :) = {sprintf('B  %2.0f %% paint, reach %5.2f m %+0.0f cm: valid', ...
                                  100 * rho, R, 100 * dd), double(dd < 0), double(s0.valid(1)), 0}; %#ok<SAGROW>
    end
end

%% C. Farthest position (CA2 §6.5): 40 ft, rear near corner at x = 16 m
% Hand, yaw 0: rear corners at (16, 0.151) and (16, 2.589) are seen at -0.53 and
% +8.14 deg, so the rear face holds the grid angles in [-0.53, 8.14] deg:
% 4 below 0 deg + 73 from 0 to 8.10 deg = 77. Worst point (far corner, 16.16 m,
% 8.1 deg off square): 0.12 * 0.990 / 16.16^2 = 4.55e-4 >= floor 4.44e-4: all valid.
% Yaw 3 deg: far corner moves to (15.87, 2.586), seen at 8.20 deg; incidence up
% to 11.2 deg; worst signal 4.58e-4: still all valid, again 77 points.
th_n = rad2deg(atan2(0.151 - o(2), 16));
for psi_deg = [0, 3]
    g = pose(16, 0.151, deg2rad(psi_deg));
    sc = lidar_model(g, bay, p, sr);
    cont = ~on_bldg(sc.xy);
    th_f = rad2deg(atan2(g.rear_far(2) - o(2), g.rear_far(1) - o(1)));
    n_rear = n_grid(0, th_f) + n_grid(th_n + 360, 360 - 1e-9);
    rows(end+1, :) = {sprintf('C  12 %%, yaw %d deg: rear-face points (hand)', psi_deg), n_rear, nnz(cont), 0}; %#ok<SAGROW>
end
rows(end+1, :) = {'C  >= 5 points for a cluster (§6.9)', 1, double(nnz(cont) >= p.proc.lid_cluster_min), 0};
s10 = sr;  s10.paint_refl = 0.10;
sc = lidar_model(pose(16, 0.151, 0), bay, p, s10);
rows(end+1, :) = {'C  10 % paint at 16 m: container lost (0)', 0, nnz(~on_bldg(sc.xy)), 0};

%% D. Rotation timing
% Scan starts at 180 deg (towards the building, D5) and turns clockwise:
% 180 deg -> 0 ms, 90 deg -> 25 ms, 0 deg -> 50 ms, 270 deg -> 75 ms after the
% start, i.e. t_offset = -100, -75, -50, -25 ms relative to delivery.
sc = lidar_model(far_away, bay, p, sr);
idx_deg = @(d) round(d / dstep) + 1;
want = [180, -0.100; 90, -0.075; 0, -0.050; 270, -0.025];
for j = 1:size(want, 1)
    rows(end+1, :) = {sprintf('D  sample at %3d deg: t_offset (s)', want(j, 1)), want(j, 2), ...
                      sc.t_offset(idx_deg(want(j, 1))), 1e-12}; %#ok<SAGROW>
end
% Moving container: straight reverse at 4 km/h, no events. The 0 deg ray hits
% the rear face square-on, and is sampled 50 ms after the scan start. Its
% reading must equal the rear position 50 ms before delivery, to within the
% slot rounding (5 ms * 1.111 m/s = 5.6 mm), and so lag the delivery-time
% position by v * 50 ms = 5.6 cm. (50 ms is exactly a slot boundary, so the
% model may use either neighbouring slot: 45 or 55 ms, i.e. 5.0 or 6.1 cm.)
% Stored ranges are single precision, hence 1e-5 m of slack.
v = p.drv.approach_speed;
runD = struct('x0', p.veh.farthest_corner_x, 'y0', 0.151, 'psi', 0, 'gamma', 0, ...
              'v0', v, 'L', L40, 'sensors', true, 'sr', sr, ...
              'events', struct('type', {}, 'trigger', {}, 'value', {}));
pD = p;  pD.sens.rng_perfect = true;        % rangers not needed here
outD = simulate_run(pD, runD);
lgD = outD.log;  scD = outD.scans;
r0 = double(scD.range(:, 1));               % 0 deg ray, every scan
x_del = lgD.x(scD.k);                       % rear x at delivery
x_mid = interp1(lgD.t, lgD.x, scD.t - 0.050);   % rear x 50 ms before delivery
ok0 = ~isnan(r0);
rows(end+1, :) = {'D  moving: |0 deg reading - x(t-50 ms)| <= 5.6 mm', 1, ...
                  double(max(abs(r0(ok0) - x_mid(ok0))) <= v * 0.005 + 1e-5), 0};
rows(end+1, :) = {'D  moving: lag vs delivery pose (m), hand v*50 ms', v * 0.050, ...
                  mean(r0(ok0) - x_del(ok0)), v * 0.006};
% Over a whole docking run the container is swept in one pass (no seam), between
% 25 ms (90 deg) and ~67 ms (most negative angle seen) after the scan start.

%% E. Timing phase (S6)
runE = runD;  runE.lid_phase = 3;
outE = simulate_run(pD, runE);
rows(end+1, :) = {'E  phase 0: first scan at t (s)', 0.10, outD.scans.t(1), 1e-9};
rows(end+1, :) = {'E  phase 3: first scan at t (s)', 0.13, outE.scans.t(1), 1e-9};
rows(end+1, :) = {'E  scan spacing (s)', p.lid.scan_period, mean(diff(outE.scans.t)), 1e-9};

%% F. Full docking run (40 ft, worst yaw and articulation, 12 % paint)
run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, ...
             'psi', p.veh.yaw_max, 'gamma', p.veh.articulation_max, ...
             'v0', p.drv.approach_speed, 'L', L40, 'sensors', false);
run.events = struct('type', {'caution', 'stop'}, 'trigger', {'x', 'rear_gap'}, ...
                    'value', {11.0, p.thr.rear_stop});
run = align_start_y0(p, run);
run.sensors = true;  run.sr = sr;
pF = p;  pF.sens.rng_perfect = true;
out = simulate_run(pF, run);
lg = out.log;  S = out.scans;
ns = numel(S.t);
n_all = zeros(ns, 1);  n_cont = n_all;  n_bldg = n_all;  t_c = NaN(ns, 2);
dirs = [cos(S.angle(:)), sin(S.angle(:))];
for i = 1:ns
    r = double(S.range(i, :))';
    v_ = ~isnan(r);
    xy = o + r(v_) .* dirs(v_, :);
    b = on_bldg(xy);
    n_all(i) = nnz(v_);  n_bldg(i) = nnz(b);  n_cont(i) = nnz(~b);
    tv = S.t_offset(v_);  tv = tv(~b);
    if ~isempty(tv), t_c(i, :) = [min(tv), max(tv)]; end
end
rows(end+1, :) = {'F  every scan >= 1000 valid points', 1, double(all(n_all >= p.lid.min_valid_points)), 0};
rows(end+1, :) = {'F  every scan sees the container (>= 5)', 1, double(all(n_cont >= p.proc.lid_cluster_min)), 0};
rows(end+1, :) = {'F  container swept in one pass (>= -75 ms)', 1, double(min(t_c(:, 1)) >= -0.075 - 1e-9), 0};

%% G. Step 3 still exact (perfect flag)
p3 = default_params();
sc3 = lidar_model(pose(4.0, 0.151, 0), bay_geometry(p3), p3);
rows(end+1, :) = {'G  perfect flag: 0 deg reads exactly 4.0 m', 4.0, sc3.range(1), 1e-12};

%% Print
fprintf('\nStep 4c RPLIDAR physics check   (%s)\n', p.version);
fprintf('Post (%.2f, %.2f) m, %d pts/scan, floor = 10 %% at %.0f m, building %.0f %%, paint %.0f %%.\n', ...
        o(1), o(2), p.lid.points_per_scan, p.lid.range_at_10pct, 100 * p.site.building_refl, 100 * sr.paint_refl);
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
fprintf('Docking run: %d scans. Valid points per scan min %d / max %d (building %d-%d, container %d-%d).\n', ...
        ns, min(n_all), max(n_all), min(n_bldg), max(n_bldg), min(n_cont), max(n_cont));
fprintf('   Container sampled %.0f to %.0f ms after scan start (scan starts at the building).\n', ...
        1000 * (min(t_c(:, 1)) + 0.1), 1000 * (max(t_c(:, 2)) + 0.1));
fprintf('Moving container at %.2f m/s: a scan shows the rear face %.1f cm further out than at delivery.\n', ...
        v, 100 * mean(r0(ok0) - x_del(ok0)));

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1150 820]);
bx = [p.site.bay_length, xb, xb];  by = [0, 0, p.site.platform_y_range(2)];

subplot(2, 2, 1);                            % empty bay
sc = lidar_model(far_away, bay, p, sr);
hold on;
plot(bx, by, 'k-', 'LineWidth', 2);
plot([0 0], p.site.platform_y_range, 'k:');
scatter(sc.xy(:, 1), sc.xy(:, 2), 6, 1000 * (sc.t_offset(sc.valid) + 0.1), 'filled');
plot(o(1), o(2), 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
plot(x_hand * [1 1], [-0.3 0.6], 'm--');
hold off;  axis equal;  grid on;  box on;
xlim([-3.5 8]);  ylim([-0.8 3.5]);
cb = colorbar;  ylabel(cb, 'ms after scan start');
xlabel('x (m)');  ylabel('y (m)');
title(sprintf('Empty bay: %d points; wall seen to x = %.2f m (hand %.2f)', nnz(sc.valid), x_wall, x_hand));

subplot(2, 2, 2);                            % container at 16 m and near
hold on;
plot(bx, by, 'k-', 'LineWidth', 2);
cols = [0.85 0.33 0.10; 0 0.45 0.74];
xs = [16, 3];
for j = 1:2
    g = pose(xs(j), 0.151, deg2rad(3));
    sc = lidar_model(g, bay, p, sr);
    plot(g.outline(:, 1), g.outline(:, 2), '-', 'Color', 0.6 + 0.4 * cols(j, :) * 0);
    plot(sc.xy(:, 1), sc.xy(:, 2), '.', 'Color', cols(j, :), 'MarkerSize', 6);
end
plot(o(1), o(2), 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
hold off;  axis equal;  grid on;  box on;
xlim([-3.5 20.5]);  ylim([-1 4]);
xlabel('x (m)');  ylabel('y (m)');
title('40 ft, yaw 3 deg, 12 % paint: rear at 16 m (red) and 3 m (blue)');

subplot(2, 2, 3);                            % points per scan over the run
hold on;
plot(S.t, n_all, 'k-', 'LineWidth', 1.2);
plot(S.t, n_bldg, '-', 'Color', [0.5 0.5 0.5]);
plot(S.t, n_cont, 'b-', 'LineWidth', 1.2);
plot(S.t([1 end]), p.lid.min_valid_points * [1 1], 'r--');
hold off;  grid on;  box on;
xlabel('t (s)');  ylabel('valid points per scan');
legend({'all', 'building', 'container', 'Table 16 floor (1,000)'}, 'Location', 'east');
title('Docking run (40 ft, 3 deg, 10 deg, 12 % paint)');

subplot(2, 2, 4);                            % scan lag of a moving container
hold on;
plot(scD.t(ok0), 100 * (r0(ok0) - x_del(ok0)), 'b.-');
plot(scD.t(ok0), 100 * (r0(ok0) - x_mid(ok0)), 'g.-');
plot(scD.t([1 end]), 100 * v * 0.05 * [1 1], 'b--');
hold off;  grid on;  box on;
xlabel('t (s)');  ylabel('0 deg reading - rear x (cm)');
legend({'vs pose at delivery', 'vs pose 50 ms earlier', 'hand: v x 50 ms'}, 'Location', 'east');
title(sprintf('Container reversing at %.2f m/s: scan lag', v));

res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S4c_lidar_physics.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 4c check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
