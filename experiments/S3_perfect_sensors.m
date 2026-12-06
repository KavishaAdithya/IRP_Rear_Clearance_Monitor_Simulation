% S3_perfect_sensors  Build step 3 check (Guide §8): zero-noise rangers and LiDAR.
%   Done when measured gaps equal true gaps at every step.
%   Inputs: none (reads default_params). Output: printed PASS/FAIL table and
%   results/S3_perfect_sensors.png; stops with an error if any check fails.
%   Rangers are compared with the analytic truth (container_geometry) by a
%   different method (ray casting), so agreement is a real check.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
assert(p.sens.rng_perfect && p.sens.lid_perfect, 'Step 3 needs both perfect-sensor flags true.');
bay = bay_geometry(p);

tol_rng = 1e-9;    % rangers: exact up to round-off [m]
% LiDAR: the nearest corner can fall between two beams. Bound on the x error:
% range x beam spacing x sin(max yaw) = 16 m x 1.96 mrad x sin 3 deg = 1.6 mm.
lid_bound = p.veh.farthest_corner_x * deg2rad(p.lid.ang_res_deg) * sin(p.veh.yaw_max);
tol_lid = 0.005;
y_wall_tol = 0.01; % points closer than this to the wall line count as wall [m]

rows = {};   % {name, expected, model, tol}

%% 1. Static poses (hand numbers)
% Verify sensor ray-casting and visibility boundaries against independent hand-calculated geometry across static container lengths and yaw angles before dynamic testing.

for L = p.veh.container_lengths
    for psi_deg = [0, 3]
        s = struct('x', 2.0, 'y', 1.0, 'psi', deg2rad(psi_deg), 'gamma', 0);
        g = container_geometry(s, L, p);
        rd = ranger_model(g, bay, p);
        % Hand number: near side at y = 1.0 + (x_i - 2.0) tan(psi), only beside the container.
        hand = 1.0 + (p.rng.x - 2.0) * tand(psi_deg);
        beside = p.rng.x >= 2.0 & p.rng.x <= 2.0 + L * cosd(psi_deg);
        hand(~beside) = NaN;
        tag = sprintf('%2.0f ft, psi=%g', L / 0.3048, psi_deg);
        for i = 1:p.rng.n
            if isnan(hand(i))
                rows(end+1, :) = {sprintf('static %s  L%d invalid (1=yes)', tag, i), ...
                                  1, double(~rd.valid(i)), 0}; %#ok<SAGROW>
            else
                rows(end+1, :) = {sprintf('static %s  L%d range (m)', tag, i), ...
                                  hand(i), rd.range(i), tol_rng}; %#ok<SAGROW>
            end
        end
        sc = lidar_model(g, bay, p);
        cont = sc.xy(:, 2) > p.site.wall_y + y_wall_tol;
        rows(end+1, :) = {sprintf('static %s  LiDAR rear gap (m)', tag), ...
                          g.rear_gap, min(sc.xy(cont, 1)), tol_lid}; %#ok<SAGROW>
    end
end

%% 2. Dynamic runs
x_caution = 11.0;
cases = struct('name', {'20 ft typical (psi 1.5, gamma 5)', '40 ft worst (psi 3, gamma 10)'}, ...
               'L', {p.veh.container_len_20ft, p.veh.container_len_40ft}, ...
               'psi', {deg2rad(1.5), p.veh.yaw_max}, ...
               'gamma', {deg2rad(5), p.veh.articulation_max});
res = struct([]);
for c = 1:numel(cases)
    run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, ...
                 'psi', cases(c).psi, 'gamma', cases(c).gamma, ...
                 'v0', p.drv.approach_speed, 'L', cases(c).L, 'sensors', false);

    run.events = struct('type', {'caution', 'stop'}, 'trigger', {'x', 'rear_gap'}, ...
                        'value', {x_caution, p.thr.rear_stop});
    run = align_start_y0(p, run);      % container ends centered on the platform
    run.sensors = true;
    out = simulate_run(p, run);
    lg = out.log;  S = out.scans;

    % Rangers: same validity mask as the truth, and same value where valid.
    truth_valid = ~isnan(lg.lat_gap_rng);
    mask_ok = isequal(truth_valid, lg.rng_valid);
    err_rng = lg.rng_range - lg.lat_gap_rng;          % NaN where invalid
    max_rng = max(abs(err_rng(truth_valid)));
    if isempty(max_rng), max_rng = 0; end

    % LiDAR: rear gap from each scan = min x of the points off the wall line.
    ns = numel(S.t);
    rg_lid = NaN(ns, 1);  n_pts = zeros(ns, 1);
    o = [bay.lid_x, bay.lid_y];
    for j = 1:ns
        r = double(S.range(j, :));
        v = ~isnan(r);
        xy = o + r(v)' .* [cos(S.angle(v))', sin(S.angle(v))'];
        cont = xy(:, 2) > p.site.wall_y + y_wall_tol;
        n_pts(j) = nnz(cont);
        if n_pts(j) > 0, rg_lid(j) = min(xy(cont, 1)); end
    end
    err_lid = rg_lid - lg.rear_gap(S.k);

    % LiDAR yaw, sanity only (last scan: the LiDAR at y = 0.30 m is then on the bay
    % side of the near-side line, so only rear-face points are near min x).
    r = double(S.range(end, :));  v = ~isnan(r);
    xy = o + r(v)' .* [cos(S.angle(v))', sin(S.angle(v))'];
    xy = xy(xy(:, 2) > p.site.wall_y + y_wall_tol, :);
    face = xy(:, 1) < min(xy(:, 1)) + p.veh.container_width * sin(p.veh.yaw_max) + 0.02;
    pf = polyfit(xy(face, 2), xy(face, 1), 1);        % x = a*y + b on the rear face
    psi_est = atan(-pf(1));

    tag = sprintf('run %d', c);
    rows(end+1, :) = {sprintf('%s rangers valid mask = truth', tag), 1, double(mask_ok), 0}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('%s rangers max |err| (m)', tag), 0, max_rng, tol_rng}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('%s LiDAR sees container every scan', tag), 1, double(all(n_pts > 0)), 0}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('%s LiDAR rear gap max |err| (m)', tag), 0, max(abs(err_lid)), tol_lid}; %#ok<SAGROW>

    res(c).name = cases(c).name;  res(c).out = out;  res(c).err_rng = err_rng;
    res(c).err_lid = err_lid;     res(c).psi_est = psi_est;
    res(c).n_valid = sum(truth_valid);   res(c).ns = ns;
end

%% 3. Print table
fprintf('\nStep 3 perfect-sensor check   (%s)\n', p.version);
fprintf('LiDAR post at (%.2f, %.2f) m (assumption A4). LiDAR tolerance %.0f mm; ', ...
        p.lid.x, p.lid.y, 1000 * tol_lid);
fprintf('beam-spacing bound %.1f mm.\n', 1000 * lid_bound);
fprintf('%-44s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 84));
n_fail = 0;
for i = 1:size(rows, 1)
    d = rows{i, 3} - rows{i, 2};
    pass = abs(d) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    resstr = 'PASS';  if ~pass, resstr = 'FAIL'; end
    fprintf('%-44s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, d, resstr);
end
fprintf('%s\n', repmat('-', 1, 84));
for c = 1:numel(res)
    lg = res(c).out.log;
    fprintf('Run %d (%s): %d s, %d LiDAR scans, ranger valid samples L1-L4 = %s\n', ...
            c, res(c).name, round(lg.t(end)), res(c).ns, mat2str(res(c).n_valid));
    fprintf('   LiDAR yaw (sanity, last scan) = %.3f deg vs true %.3f deg\n', ...
            rad2deg(res(c).psi_est), rad2deg(lg.psi(end)));
end

%% 4. Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);
for c = 1:numel(res)
    lg = res(c).out.log;  S = res(c).out.scans;
    subplot(3, 2, c);
    plot(lg.t, 1000 * res(c).err_rng, 'LineWidth', 1.2);
    grid on;  xlabel('t (s)');  ylabel('ranger error (mm)');
    title(sprintf('Run %d rangers: measured - true', c));
    legend(arrayfun(@(i) sprintf('L%d', i), 1:p.rng.n, 'UniformOutput', false), 'Location', 'best');
    subplot(3, 2, 2 + c);
    plot(S.t, 1000 * res(c).err_lid, '.-');
    grid on;  xlabel('t (s)');  ylabel('LiDAR rear-gap error (mm)');
    title(sprintf('Run %d LiDAR: min x of points - true rear gap', c));
end
% Snapshot: one scan of run 2 halfway through, with the true outline.
subplot(3, 2, [5 6]);
lg = res(2).out.log;  S = res(2).out.scans;  j = round(numel(S.t) / 2);
r = double(S.range(j, :));  v = ~isnan(r);
o = [bay.lid_x, bay.lid_y];
xy = o + r(v)' .* [cos(S.angle(v))', sin(S.angle(v))'];
g = container_geometry(struct('x', lg.x(S.k(j)), 'y', lg.y(S.k(j)), ...
                              'psi', lg.psi(S.k(j)), 'gamma', 0), res(2).out.run.L, p);
hold on;
plot(bay.wall_x, bay.wall_y, 'k-', 'LineWidth', 3);
plot(g.outline(:, 1), g.outline(:, 2), 'b-', 'LineWidth', 1.5);
plot(xy(:, 1), xy(:, 2), 'r.', 'MarkerSize', 4);
plot(o(1), o(2), 'kd', 'MarkerFaceColor', 'c', 'MarkerSize', 8);
plot(bay.rng_x, bay.rng_y, 'ks', 'MarkerFaceColor', 'y', 'MarkerSize', 7);
hold off;  axis equal;  grid on;  box on;
xlim([-0.5, p.site.bay_length]);  ylim([-0.5, 4]);
xlabel('x (m)');  ylabel('y (m)');
title(sprintf('Run 2 scan at t = %.1f s: LiDAR points (red) on the true outline (blue)', S.t(j)));
legend({'wall', 'container (true)', 'LiDAR points', 'LiDAR post', 'rangers'}, 'Location', 'eastoutside');

res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S3_perfect_sensors.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 3 check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
