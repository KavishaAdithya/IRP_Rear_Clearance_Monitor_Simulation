% S4a_ranger_physics  Build step 4a check: TF-Luna beam, signal and range window.
%   No random error yet (step 4b), so every result can be checked against a
%   hand number from the TF-Luna manual.
%   Inputs: none (reads default_params). Output: printed PASS/FAIL table and
%   results/S4a_ranger_physics.png; stops with an error if any check fails.
%   Checks:
%     A  full spot on a flat side: range and Amp equal the hand numbers
%     B  reach at 10/12/50/90 % paint equals 2.5*sqrt(rho/0.10)
%     C  0.2 m clamp (decision D3)
%     D  spot half on, half off the container (rear corner passing a ranger)
%     E  5 vs 9 beam rays give the same answer (assumption A11)
%     F  full docking run: readings equal the truth away from edges and limits
%     G  step 3 is untouched (perfect flag still gives exact readings)

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
p.sens.rng_perfect = false;                 % this script tests the realistic ranger
bay = bay_geometry(p);
sr = sensor_realisation(p, 'nominal');      % paint 12 %
rho = sr.paint_refl;
x1 = p.rng.x(1);                            % L1 position, used for static poses
amp_hand = @(rho, y) p.rng.amp_floor * (rho / y^2) / p.rng.sig_ref;   % full spot, square-on
reach_hand = @(rho) p.rng.range_max * sqrt(rho / p.rng.refl_ref);

rows = {};   % {name, expected, model, tol}

%% A. Full spot on a flat side (psi = 0), gap 1.0 m
% Hand: range = 1.000 m; Amp = 100 * (0.12/1^2) / (0.10/2.5^2) = 750.
% The outer rays travel 1/cos(1 deg) = 1.00015 times further: below 0.2 mm.
y = 1.0;
rd = ranger_model(container_geometry(struct('x', 0.5, 'y', y, 'psi', 0, 'gamma', 0), ...
                  p.veh.container_len_20ft, p), bay, p, sr);
rows(end+1, :) = {'A  range, gap 1.0 m (m)', y, rd.range(1), 2e-4};
rows(end+1, :) = {'A  Amp, gap 1.0 m, 12 % paint', amp_hand(rho, y), rd.amp(1), 0.001 * amp_hand(rho, y)};
rows(end+1, :) = {'A  status ok (0)', 0, rd.status(1), 0};

%% B. Reach against paint reflectivity
% Hand: reach = 2.5 * sqrt(rho / 0.10). Container placed 1 cm inside and 1 cm
% outside the hand reach: valid inside, invalid ("weak", status 3) outside.
rho_list = [0.10, 0.12, 0.50, 0.90];
for rr = rho_list
    s2 = sr;  s2.paint_refl = rr;
    R = reach_hand(rr);
    for dy = [-0.01, 0.01]
        g = container_geometry(struct('x', 0.5, 'y', R + dy, 'psi', 0, 'gamma', 0), ...
                               p.veh.container_len_20ft, p);
        rd = ranger_model(g, bay, p, s2);
        want = double(dy < 0);
        rows(end+1, :) = {sprintf('B  %2.0f %% paint, reach %.2f m %+0.0f cm: valid', ...
                                  100 * rr, R, 100 * dy), want, double(rd.valid(1)), 0}; %#ok<SAGROW>
    end
end
rows(end+1, :) = {'B  model reach at 90 % <= datasheet 8 m', 1, ...
                  double(reach_hand(0.90) <= p.rng.dist_limit_max), 0};

%% C. Clamp below 0.2 m (decision D3)
for yc = [0.15, 0.25]
    rd = ranger_model(container_geometry(struct('x', 0.5, 'y', yc, 'psi', 0, 'gamma', 0), ...
                      p.veh.container_len_20ft, p), bay, p, sr);
    want_r = max(yc, p.rng.range_min);
    want_st = 2 * (yc < p.rng.range_min);
    rows(end+1, :) = {sprintf('C  gap %.2f m: reading (m)', yc), want_r, rd.range(1), 2e-4}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('C  gap %.2f m: status (2 = clamped)', yc), want_st, rd.status(1), 0}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('C  gap %.2f m: valid', yc), 1, double(rd.valid(1)), 0}; %#ok<SAGROW>
end

%% D. Spot partly on the container (rear corner passing L1), gap 1.0 m
% With 5 rays at -1, -0.5, 0, +0.5, +1 deg, ray j meets the side line at
% x = x1 + y*tan(a_j). Rear 1 mm short of L1 -> 3 rays on the side (Amp x 0.6);
% rear 1 mm beyond L1 -> 2 rays (Amp x 0.4). Hand fractions, cos^3 ignored.
full = amp_hand(rho, y);
for d = [-0.001, 0.001]
    g = container_geometry(struct('x', x1 + d, 'y', y, 'psi', 0, 'gamma', 0), ...
                           p.veh.container_len_20ft, p);
    rd = ranger_model(g, bay, p, sr);
    want = 0.6 * (d < 0) + 0.4 * (d > 0);
    rows(end+1, :) = {sprintf('D  rear %+.0f mm from L1: Amp / full', 1000 * d), ...
                      want, rd.amp(1) / full, 0.002}; %#ok<SAGROW>
end
% Sweep for the figure: rear corner from 6 cm before to 6 cm past L1.
dsweep = -0.06:0.0005:0.06;
frac = NaN(size(dsweep));  frac9 = frac;
p9 = p;  p9.rng.n_beam_rays = 9;
for j = 1:numel(dsweep)
    g = container_geometry(struct('x', x1 + dsweep(j), 'y', y, 'psi', 0, 'gamma', 0), ...
                           p.veh.container_len_20ft, p);
    a5 = ranger_model(g, bay, p, sr);   a9 = ranger_model(g, bay, p9, sr);
    frac(j) = a5.amp(1) / full;         frac9(j) = a9.amp(1) / full;
end
frac(isnan(frac)) = 0;  frac9(isnan(frac9)) = 0;
spot_half = y * tan(p.rng.beam / 2);        % half spot width at 1 m = 1.75 cm

%% F + E. Full docking run (40 ft, worst yaw and articulation), 5 and 9 rays
run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, ...
             'psi', p.veh.yaw_max, 'gamma', p.veh.articulation_max, ...
             'v0', p.drv.approach_speed, 'L', p.veh.container_len_40ft, 'sensors', false);
run.events = struct('type', {'caution', 'stop'}, 'trigger', {'x', 'rear_gap'}, ...
                    'value', {11.0, p.thr.rear_stop});
run = align_start_y0(p, run);               % ends centred on the platform
run.sensors = true;  run.sr = sr;
pr = p;  pr.sens.lid_perfect = true;        % LiDAR stays perfect until step 4c
out = simulate_run(pr, run);
pr9 = pr;  pr9.rng.n_beam_rays = 9;
out9 = simulate_run(pr9, run);
lg = out.log;  lg9 = out9.log;

truth = lg.lat_gap_rng;                     % NaN where the ranger is not beside the container
% Distance of each ranger from the nearest container end (rear or front), along x.
% A yawed end face is slanted: it spans W*sin(psi) in x (12.8 cm at 3 deg). While
% it passes a ranger the beam meets it at a grazing angle, so the return is weak.
L = run.L;  W = p.veh.container_width;
x_rear = lg.x;  x_front = lg.x + L * cos(lg.psi);
span = W * sin(lg.psi);                     % x extent of each slanted end face
d_iv = @(x, a, b) max(max(a - x, x - b), 0);   % distance from x to interval [a, b]
d_end = min(d_iv(p.rng.x, x_rear - span, x_rear), d_iv(p.rng.x, x_front - span, x_front));
edge_band = 0.05;                           % 5 cm: covers the 1.75-5 cm half spot
R12 = reach_hand(rho);
clean = ~isnan(truth) & d_end > edge_band & truth >= p.rng.range_min & truth <= R12 - 0.02;
far   = ~isnan(truth) & d_end > edge_band & truth >  R12 + 0.02;
close = ~isnan(truth) & d_end > edge_band & truth <  p.rng.range_min;

err = lg.rng_range - truth;
rows(end+1, :) = {'F  clean samples all valid', 1, double(all(lg.rng_valid(clean))), 0};
rows(end+1, :) = {'F  clean samples max |err| (m)', 0, max(abs(err(clean))), 1e-3};
rows(end+1, :) = {'F  beyond reach: all invalid', 1, double(~any(lg.rng_valid(far))), 0};
rows(end+1, :) = {'F  below 0.2 m: all clamped', 1, double(all(lg.rng_status(close) == 2)), 0};
rows(end+1, :) = {'F  no reading when not beside', 1, double(~any(lg.rng_valid(isnan(truth) & d_end > edge_band))), 0};

both = lg.rng_valid & lg9.rng_valid & clean;
rows(end+1, :) = {'E  5 vs 9 rays: max |range diff| (m)', 0, ...
                  max(abs(lg.rng_range(both) - lg9.rng_range(both))), 1e-3};
n_disagree = nnz(lg.rng_valid ~= lg9.rng_valid);
n_disagree_clean = nnz(lg.rng_valid(clean) ~= lg9.rng_valid(clean));
rows(end+1, :) = {'E  5 vs 9 rays: validity differs (clean)', 0, n_disagree_clean, 0};

%% G. Step 3 still exact (regression)
p3 = default_params();                      % both perfect flags true
g = container_geometry(struct('x', 0.5, 'y', 1.234, 'psi', 0, 'gamma', 0), ...
                       p.veh.container_len_40ft, p3);
rd3 = ranger_model(g, bay, p3);
rows(end+1, :) = {'G  perfect flag: L1 reads exactly 1.234 m', 1.234, rd3.range(1), 1e-12};

%% Print table
fprintf('\nStep 4a TF-Luna physics check   (%s)\n', p.version);
fprintf('Paint %.0f %%, %d beam rays, Amp floor %d at %.0f %%/%.1f m, clamp below %.1f m.\n', ...
        100 * rho, p.rng.n_beam_rays, p.rng.amp_floor, 100 * p.rng.refl_ref, ...
        p.rng.range_max, p.rng.range_min);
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
st = lg.rng_status(~isnan(truth));
fprintf('Run: %.1f s, 40 ft, psi 3 deg, gamma 10 deg. Ranger samples beside the container: %d\n', ...
        lg.t(end), numel(st));
fprintf('   ok %d | clamped %d | weak (beyond reach or spot edge) %d | none %d\n', ...
        nnz(st == 0), nnz(st == 2), nnz(st == 3), nnz(st == 1));
fprintf('   5 vs 9 rays: validity differs in %d samples (allowed only within %.0f cm of a container end).\n', ...
        n_disagree, 100 * edge_band);

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);

subplot(2, 2, 1);                            % Amp against distance
r_ax = linspace(0.2, 8.5, 400);
cols = lines(numel(rho_list));
hold on;
for j = 1:numel(rho_list)
    plot(r_ax, p.rng.amp_floor * (rho_list(j) ./ r_ax.^2) / p.rng.sig_ref, ...
         'Color', cols(j, :), 'LineWidth', 1.3);
end
plot(r_ax([1 end]), p.rng.amp_floor * [1 1], 'k--');
plot(p.rng.range_max, p.rng.amp_floor, 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
plot(p.rng.dist_limit_max, p.rng.amp_floor * (0.9 / 8^2) / p.rng.sig_ref, 'ks', ...
     'MarkerFaceColor', 'y', 'MarkerSize', 8);
hold off;  set(gca, 'YScale', 'log');  grid on;  box on;
xlabel('distance r (m)');  ylabel('Amp (datasheet units)');
title('Return signal vs distance (Amp < 100 = invalid)');
legend([arrayfun(@(r) sprintf('%.0f %% paint', 100 * r), rho_list, 'UniformOutput', false), ...
        {'Amp floor 100', 'datasheet: 2.5 m @ 10 %', 'datasheet: 8 m @ 90 %'}], 'Location', 'northeast');

subplot(2, 2, 2);                            % spot edge
hold on;
plot(1000 * dsweep, frac, 'b-', 'LineWidth', 1.5);
plot(1000 * dsweep, frac9, 'r--', 'LineWidth', 1.2);
lim = p.rng.amp_floor / full;
plot(1000 * dsweep([1 end]), lim * [1 1], 'k:');
plot(1000 * spot_half * [-1 -1], [0 1.05], 'g-');
plot(1000 * spot_half * [1 1], [0 1.05], 'g-');
hold off;  grid on;  box on;  ylim([0 1.05]);
xlabel('rear corner position minus L1 position (mm)');
ylabel('Amp / Amp with full spot');
title('Rear corner passing L1 (gap 1.0 m, 12 % paint)');
legend({'5 rays', '9 rays', 'validity floor', 'spot edge (\pm17.5 mm)'}, 'Location', 'east');

subplot(2, 2, 3);                            % measured vs true over the run
rc = [0 0.45 0.74; 0.85 0.33 0.10; 0.93 0.69 0.13; 0.49 0.18 0.56];   % L1-L4 colours
h = zeros(1, p.rng.n);
hold on;
for i = 1:p.rng.n
    plot(lg.t, truth(:, i), '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 3);
end
for i = 1:p.rng.n
    h(i) = plot(lg.t, lg.rng_range(:, i), '.', 'Color', rc(i, :), 'MarkerSize', 5);
end
h(end+1) = plot(lg.t([1 end]), R12 * [1 1], 'k--');
h(end+1) = plot(lg.t([1 end]), p.rng.range_min * [1 1], 'k:');
hold off;  grid on;  box on;
xlabel('t (s)');  ylabel('lateral gap (m)');
title('Run: TF-Luna readings (dots) on the truth (grey)');
legend(h, {'L1', 'L2', 'L3', 'L4', sprintf('reach at %.0f %% (%.2f m)', 100 * rho, R12), ...
           '0.2 m clamp'}, 'Location', 'northeast');

subplot(2, 2, 4);                            % status strip: one row per ranger
imagesc(lg.t, 1:p.rng.n, lg.rng_status');
colormap(gca, [0.20 0.70 0.20; 0.85 0.85 0.85; 0.20 0.40 0.90; 0.90 0.20 0.20]);
caxis([-0.5 3.5]);
cb = colorbar;  set(cb, 'YTick', 0:3, 'YTickLabel', {'ok', 'no target', 'clamped 0.2 m', 'weak (Amp<100)'});
set(gca, 'YDir', 'normal', 'YTick', 1:p.rng.n, 'YTickLabel', {'L1', 'L2', 'L3', 'L4'});
xlabel('t (s)');
title('Status of each ranger over the run');

res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'S4a_ranger_physics.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 4a check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
