% S4_realistic_sensors  Build step 4 check (Guide §8): realistic TF-Luna and RPLIDAR S3.
%   Done when a still container gives errors inside the Table 12 budget and the
%   coverage map matches CA2 §6.5.
%   Inputs: none (reads default_params, sets p.sens.perfect = false).
%   Outputs: printed PASS/FAIL table, results/S4_realistic_sensors.png and
%   results/S4_coverage_map.png; stops with an error if any check fails.
%   Error model (plan rev. 2): Table 12 terms only. Datasheet accuracy as
%   N(0, sigma) truncated at the accuracy limit (per frame / point), surface
%   variation as a per-run constant U(-2.5, 2.5) cm, 1 cm output step.
%   The rest of the 15 cm R3 tolerance is kept for environment effects (O8).
%   Truth (dbg outputs) is used here for verification only.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
p.sens.perfect = false;
bay = bay_geometry(p);
R = scenario_ranges(p);
rng(p.runs.seed_base);                 % fixed seed for the whole script

rows = {};   % {name, expected, model, tol}
add = @(rows, name, expd, model, tol) [rows; {name, expd, model, tol}];
L20 = p.veh.container_len_20ft;  L40 = p.veh.container_len_40ft;
pose = @(x, y, psi) struct('x', x, 'y', y, 'psi', psi, 'gamma', 0);
nominal = @() draw_sensor_realisation(p, [], 'nominal');

%% 0. Hand numbers (Table 12 terms)
% Variance of a standard normal truncated at +/-a: 1 - 2 a phi(a) / (2 Phi(a) - 1).
tsig = @(s, b) s * sqrt(1 - 2 * (b / s) * exp(-(b / s)^2 / 2) / sqrt(2 * pi) / erf((b / s) / sqrt(2)));
sig_q = p.rng.res_step / sqrt(12);
hand.rng.noise = tsig(p.rng.sigma, p.rng.accuracy);
hand.lid.noise = tsig(p.lid.sigma, p.lid.accuracy);
hand.rng.surf  = p.rng.surface_var / sqrt(3);
hand.lid.surf  = p.lid.surface_var / sqrt(3);
hand.rng.rss = sqrt(hand.rng.noise^2 + sig_q^2 + hand.rng.surf^2);
hand.lid.rss = sqrt(hand.lid.noise^2 + sig_q^2 + hand.lid.surf^2);

%% 1. Error primitives
e = trunc_randn(1e5, p.rng.sigma, p.rng.accuracy);
rows = add(rows, 'trunc_randn ranger: sigma (cm)', 100 * hand.rng.noise, 100 * std(e), 0.05);
rows = add(rows, 'trunc_randn ranger: max |e| <= 6 cm (1=yes)', 1, double(max(abs(e)) <= p.rng.accuracy), 0);
e = trunc_randn(1e5, p.lid.sigma, p.lid.accuracy);
rows = add(rows, 'trunc_randn LiDAR: sigma (cm)', 100 * hand.lid.noise, 100 * std(e), 0.05);
rows = add(rows, 'trunc_randn LiDAR: max |e| <= 3 cm (1=yes)', 1, double(max(abs(e)) <= p.lid.accuracy), 0);

%% 2. Zero-noise equivalence with the perfect model (inside the range window)
pp = p;  pp.sens.perfect = true;
dmax_r = 0;  dmax_l = 0;
for L = [L20, L40]
    for psi = [0, p.veh.yaw_max]
        g = container_geometry(pose(2.0, 1.0, psi), L, p);
        a = ranger_model(g, bay, pp);
        [b, bd] = ranger_model(g, bay, p, nominal());
        both = a.valid & b.valid;
        dmax_r = max([dmax_r, abs(a.range(both) - b.range(both))]);
        sa = lidar_model(g, bay, pp);
        [~, sd] = lidar_model(g, bay, p, nominal());
        both = sd.is_cont & ~isnan(sa.range);
        dmax_l = max([dmax_l, abs(sa.range(both) - double(sd.r_true(both)))]);
        if ~isequal(a.valid, b.valid), dmax_r = Inf; end %#ok<*NASGU>
    end
end
rows = add(rows, 'zero-noise ranger = perfect, max diff (cm)', 0, 100 * dmax_r, 100 * (p.rng.resolution_err + 0.003));
rows = add(rows, 'zero-noise LiDAR true range = perfect (mm)', 0, 1000 * dmax_l, 1e-6);

%% 3. Still container: Table 12 budget (the step-4 "done" test)
n_real = 40;  n_frm = 50;  n_scan = 3;     % per pose: 40 realisations x 50 frames / 3 scans
ER = {};  EG = {};  EL = {};             % collected per realisation, joined after
for L = [L20, L40]
    for psi = [0, p.veh.yaw_max]
        for gap = [0.3, 1.0, 1.5, 2.0]
            for xr = [2.0, 8.0]
                g = container_geometry(pose(xr, gap, psi), L, p);
                for q = 1:n_real
                    sr = draw_sensor_realisation(p, R, 'random');
                    er_q = NaN(n_frm, p.rng.n);  eg_q = NaN(n_frm, p.rng.n);
                    for f = 1:n_frm
                        [rd, dd] = ranger_model(g, bay, p, sr);
                        ok = rd.status == 0;
                        er_q(f, ok) = rd.range(ok) - dd.r_true(ok);
                        eg_q(f, ok) = rd.range(ok) - g.lat_gap_rng(ok);
                    end
                    ER{end+1} = er_q(~isnan(er_q))'; %#ok<SAGROW>
                    EG{end+1} = eg_q(~isnan(eg_q))'; %#ok<SAGROW>
                    for f = 1:n_scan
                        [sc, sd] = lidar_model(g, bay, p, sr);
                        EL{end+1} = sc.range(sd.is_cont) - sd.r_true(sd.is_cont); %#ok<SAGROW>
                    end
                end
            end
        end
    end
end
er = [ER{:}];  eg = [EG{:}];  el = [EL{:}];
st.rng = [max(abs(er)), local_pct(abs(er), 0.997), mean(er), std(er)];
st.lid = [max(abs(el)), local_pct(abs(el), 0.997), mean(el), std(el)];
rows = add(rows, 'static ranger max |err| <= 9 cm (1=yes)', 1, double(st.rng(1) <= p.rng.worst_case_err + 1e-9), 0);
rows = add(rows, 'static LiDAR max |err| <= 6 cm (1=yes)', 1, double(st.lid(1) <= p.lid.worst_case_err + 1e-9), 0);
rows = add(rows, 'static ranger mean err (cm)', 0, 100 * st.rng(3), 0.3);
rows = add(rows, 'static LiDAR mean err (cm)', 0, 100 * st.lid(3), 0.3);
rows = add(rows, 'static ranger sigma (cm), RSS hand', 100 * hand.rng.rss, 100 * st.rng(4), 10 * hand.rng.rss);
rows = add(rows, 'static LiDAR sigma (cm), RSS hand', 100 * hand.lid.rss, 100 * st.lid(4), 10 * hand.lid.rss);
rows = add(rows, 'static ranger gap err incl. beam <= 9.3 cm (1=yes)', 1, double(max(abs(eg)) <= p.rng.worst_case_err + 0.003), 0);

%% 4. Clamp below the TF-Luna minimum range (decision D3)
g = container_geometry(pose(0.5, p.dock.clearance, 0), L40, p);
[rd, dd] = ranger_model(g, bay, p, nominal());
rows = add(rows, sprintf('clamp: gap %.3f m -> all L1-L4 status 2 (1=yes)', p.dock.clearance), 1, double(all(rd.status == 2)), 0);
rows = add(rows, 'clamp: all valid (1=yes)', 1, double(all(rd.valid)), 0);
rows = add(rows, 'clamp: reading (m)', p.rng.range_min, max(rd.range), 1e-12);
g = container_geometry(pose(0.5, 0.25, 0), L40, p);
rd = ranger_model(g, bay, p, nominal());
rows = add(rows, 'gap 0.25 m: status 0, reading (m)', 0.25, max(rd.range .* (rd.status == 0)), 1e-9);

%% 5. Reach and range window (noise-free)
reach_rng = @(rho, y) ranger_model(container_geometry(pose(0.5, y, 0), L40, p), bay, p, ...
                                   setfield(nominal(), 'paint_refl', rho)); %#ok<SFLD>
rd = reach_rng(0.10, 2.49);  rows = add(rows, 'TF-Luna 10 %: 2.49 m valid (1=yes)', 1, double(all(rd.valid)), 0);
rd = reach_rng(0.10, 2.51);  rows = add(rows, 'TF-Luna 10 %: 2.51 m weak, status 3 (1=yes)', 1, double(all(rd.status == 3)), 0);
rd = reach_rng(0.90, 7.49);  rows = add(rows, 'TF-Luna 90 %: 7.49 m valid (1=yes)', 1, double(all(rd.valid)), 0);
rd = reach_rng(0.90, 7.51);  rows = add(rows, 'TF-Luna 90 %: 7.51 m weak (1=yes)', 1, double(all(rd.status == 3)), 0);
lid_ray = @(rho, X) lidar_model(container_geometry(pose(X, 0.2, 0), L20, p), bay, p, ...
                                setfield(nominal(), 'paint_refl', rho), 0); %#ok<SFLD>
reach12 = p.lid.range_at_10pct * sqrt(p.lid.min_reflectivity / 0.10);
s = lid_ray(0.10, 14.99);  rows = add(rows, 'LiDAR 10 %: 14.99 m valid (1=yes)', 1, double(s.valid), 0);
s = lid_ray(0.10, 15.01);  rows = add(rows, 'LiDAR 10 %: 15.01 m no return (1=yes)', 1, double(~s.valid), 0);
s = lid_ray(0.12, p.lid.needed_reach);  rows = add(rows, 'LiDAR 12 %: 16.3 m needed reach valid (1=yes)', 1, double(s.valid), 0);
s = lid_ray(0.12, reach12 - 0.01);  rows = add(rows, sprintf('LiDAR 12 %%: %.2f m valid (1=yes)', reach12 - 0.01), 1, double(s.valid), 0);
s = lid_ray(0.12, reach12 + 0.01);  rows = add(rows, sprintf('LiDAR 12 %%: %.2f m no return (1=yes)', reach12 + 0.01), 1, double(~s.valid), 0);
srz = nominal();  srz.cont_zlo = p.rng.z + 0.1;     % forced: body above the sensors
g = container_geometry(pose(2.0, 1.0, 0), L40, p);
rd = ranger_model(g, bay, p, srz);
rows = add(rows, 'forced z miss: rangers status 4 (1=yes)', 1, double(all(rd.status(~isnan(g.lat_gap_rng)) == 4)), 0);
[~, sd] = lidar_model(g, bay, p, srz);
rows = add(rows, 'forced z miss: LiDAR container points', 0, nnz(sd.is_cont), 0);

%% 6. Beam width (2 deg, 5 rays)
g = container_geometry(pose(p.rng.x(2) + 0.01, 1.0, 0), L20, p);   % rear corner 1 cm past L2
p1 = p;  p1.rng.n_beam_rays = 1;
rd5 = ranger_model(g, bay, p, nominal());
rd1 = ranger_model(g, bay, p1, nominal());
rows = add(rows, 'beam: L2 sees corner 1 cm past it, 5 rays (1=yes)', 1, double(rd5.valid(2)), 0);
rows = add(rows, 'beam: centre ray alone misses it (1=yes)', 1, double(~rd1.valid(2)), 0);
p9 = p;  p9.rng.n_beam_rays = 9;  dmax = 0;
for q = 1:200
    psi = p.veh.yaw_max * rand;  L = p.veh.container_lengths(randi(2));
    g = container_geometry(pose(16 * rand, 0.3 + 2 * rand, psi), L, p);
    [~, d5] = ranger_model(g, bay, p, nominal());
    [~, d9] = ranger_model(g, bay, p9, nominal());
    % Flat side only: rangers at least 0.2 m from either end of the container
    % (at a corner the beam can see the end face, where more rays legitimately differ).
    x_ends = [min(g.outline(:, 1)), max(g.outline(:, 1))];
    flat = p.rng.x > x_ends(1) + 0.2 & p.rng.x < x_ends(2) - 0.2;
    both = flat & ~isnan(d5.r_true) & ~isnan(d9.r_true);
    dmax = max([dmax, abs(d5.r_true(both) - d9.r_true(both))]);
end
rows = add(rows, 'beam: 5 vs 9 rays max diff (mm)', 0, 1000 * dmax, 1.0);

%% 7. Coverage map (CA2 §6.5)
fprintf('Computing the coverage map ...\n');
cov = coverage_map(p);
n_miss = 0;  n_lid_blind = 0;
for c = 1:numel(cov.cases)
    n_miss = n_miss + nnz(cov.miss_rng{c});
    n_lid_blind = n_lid_blind + nnz(~cov.lid_ok{c});
end
rows = add(rows, 'coverage: ranger beside, gap <= 1.7 m, no reading', 0, n_miss, 0);
rows = add(rows, 'coverage: LiDAR < 5 container points (12 % paint)', 0, n_lid_blind, 0);

%% 8. Dynamic runs (S3 cases, realistic sensors, rotating LiDAR, fixed seed)
x_caution = 11.0;
cases = struct('name', {'20 ft typical (psi 1.5, gamma 5)', '40 ft worst (psi 3, gamma 10)'}, ...
               'L', {L20, L40}, 'psi', {deg2rad(1.5), p.veh.yaw_max}, ...
               'gamma', {deg2rad(5), p.veh.articulation_max});
res = struct([]);
for c = 1:numel(cases)
    run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, ...
                 'psi', cases(c).psi, 'gamma', cases(c).gamma, ...
                 'v0', p.drv.approach_speed, 'L', cases(c).L, 'sensors', false, ...
                 'seed', p.runs.seed_base + c);
    run.events = struct('type', {'caution', 'stop'}, 'trigger', {'x', 'rear_gap'}, ...
                        'value', {x_caution, p.thr.rear_stop});
    run = align_start_y0(p, run);
    run.sensors = true;
    out = simulate_run(p, run);
    lg = out.log;  S = out.scans;  sr = out.sens_real;

    % Rangers.
    ok = lg.rng_status == 0;
    e_true = lg.rng_range(ok) - lg.rng_true(ok);
    % Gap error vs the centre-line truth only where the ranger faces the flat
    % near side (>= 0.2 m from either end, as in section 6). Near a yawed end the
    % slanted end face spans W*sin(psi) of x, and an off-centre ray of the 2 deg
    % beam can meet it far nearer than the centre line does: a correct beam
    % reading, but not the centre-line gap (that case is covered by e_true).
    W = p.veh.container_width;  Lc = cases(c).L;
    cx = [lg.x, lg.x - W * sin(lg.psi)];                    % rear corners
    cx = [cx, cx + Lc * cos(lg.psi)];                       % + front corners
    xr = p.rng.x(:)';
    flat = xr > min(cx, [], 2) + 0.2 & xr < max(cx, [], 2) - 0.2;
    e_gap  = lg.rng_range(ok & flat) - lg.lat_gap_rng(ok & flat);
    e_end  = lg.rng_range(ok & ~flat) - lg.lat_gap_rng(ok & ~flat);
    deep = lg.lat_gap_rng < p.rng.range_min - 0.005;           % clearly inside 0.2 m
    clamp_ok = all(lg.rng_status(deep) == 2);
    n_clamp = nnz(lg.rng_status == 2);

    % LiDAR: per-point error, scan period, valid points, rear-gap skew.
    ep = double(S.range(S.is_cont)) - double(S.r_true(S.is_cont));
    per = diff(S.t);
    ns = numel(S.t);  rg = NaN(ns, 1);
    for j = 1:ns
        m = S.is_cont(j, :);
        if any(m)
            rg(j) = min(bay.lid_x + double(S.range(j, m)) .* cos(double(S.angle(j, m))));
        end
    end
    rg_true = interp1(lg.t, lg.rear_gap, S.t);
    skew = rg - rg_true;
    skew_bound = p.lid.worst_case_err + run.v0 * (sr.lid_period + p.sim.dt) + 0.002;

    % Reproducibility: same seed, same log and scans.
    out2 = simulate_run(p, run);
    same = isequaln(out.log, out2.log) && isequaln(out.scans, out2.scans);

    tag = sprintf('run %d', c);
    rows = add(rows, sprintf('%s ranger max |meas - true beam| <= 9 cm (1=yes)', tag), 1, double(max(abs(e_true)) <= p.rng.worst_case_err + 1e-9), 0);
    rows = add(rows, sprintf('%s ranger flat-side gap |err| <= 9.3 cm (1=yes)', tag), 1, double(max(abs(e_gap)) <= p.rng.worst_case_err + 0.003), 0);
    rows = add(rows, sprintf('%s gap < 0.2 m -> clamped (1=yes)', tag), 1, double(clamp_ok), 0);
    rows = add(rows, sprintf('%s LiDAR point max |err| <= 6 cm (1=yes)', tag), 1, double(max(abs(ep)) <= p.lid.worst_case_err + 1e-5), 0);
    rows = add(rows, sprintf('%s LiDAR scan period = drawn period (ms)', tag), 1000 * sr.lid_period, 1000 * mean(per), 1e-6);
    rows = add(rows, sprintf('%s scan rate within 10 Hz +/-10 %% (1=yes)', tag), 1, double(all(abs(1 ./ per - p.lid.rate) <= p.lid.rate * p.lid.rate_tol + 1e-9)), 0);
    rows = add(rows, sprintf('%s min valid points per scan >= 1000 (1=yes)', tag), 1, double(min(S.n_valid) >= p.lid.min_valid_points), 0);
    rows = add(rows, sprintf('%s rear-gap skew within bound (1=yes)', tag), 1, double(all(abs(skew(~isnan(skew))) <= skew_bound)), 0);
    rows = add(rows, sprintf('%s same seed -> identical run (1=yes)', tag), 1, double(same), 0);

    res(c).name = cases(c).name;  res(c).out = out;  res(c).e_gap = e_gap;
    res(c).ep = ep;  res(c).skew = skew;  res(c).skew_bound = skew_bound;
    res(c).n_clamp = n_clamp;  res(c).sr = sr;  res(c).e_end = e_end;
end

%% 9. Print
fprintf('\nStep 4 realistic-sensor check   (%s)\n', p.version);
fprintf('%-52s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 92));
n_fail = 0;
for i = 1:size(rows, 1)
    d = rows{i, 3} - rows{i, 2};
    pass = abs(d) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    resstr = 'PASS';  if ~pass, resstr = 'FAIL'; end
    fprintf('%-52s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, d, resstr);
end
fprintf('%s\n', repmat('-', 1, 92));

fprintf('\nError budget, still container (cm)       worst case   RSS 3sigma   MC max   MC 99.7 %%   MC sigma   reserve for environment\n');
fprintf('  TF-Luna (%7d readings)              %8.2f   %10.2f   %6.2f   %9.2f   %8.2f   %6.2f (15 - MC max)\n', numel(er), ...
        100 * p.rng.worst_case_err, 300 * hand.rng.rss, 100 * st.rng(1), 100 * st.rng(2), 100 * st.rng(4), 100 * (p.req.R3_tol - st.rng(1)));
fprintf('  RPLIDAR S3 (%7d points)            %8.2f   %10.2f   %6.2f   %9.2f   %8.2f   %6.2f\n', numel(el), ...
        100 * p.lid.worst_case_err, 300 * hand.lid.rss, 100 * st.lid(1), 100 * st.lid(2), 100 * st.lid(4), 100 * (p.req.R3_tol - st.lid(1)));
fprintf('  Hand sigma terms: ranger noise %.2f, LiDAR noise %.2f, resolution %.2f, surface %.2f cm\n', ...
        100 * hand.rng.noise, 100 * hand.lid.noise, 100 * sig_q, 100 * hand.rng.surf);
fprintf('  Reach model: TF-Luna %.2f m at 10 %%, %.2f m at 90 %% (datasheet %.1f m); LiDAR %.2f m at 10 %%, %.2f m at 12 %% (needed %.1f m)\n', ...
        p.rng.range_max, p.rng.range_max * 3, p.rng.range_max_90, p.lid.range_at_10pct, reach12, p.lid.needed_reach);

fprintf('\nCoverage (rangers at 10 %% paint, LiDAR at 12 %%; grid x %.2f-%.2f m, gap %.2f-%.2f m):\n', ...
        cov.xs(1), cov.xs(end), cov.gaps(1), cov.gaps(end));
for c = 1:numel(cov.cases)
    none = cov.n_rng{c} == 0;
    xs_none = cov.xs(any(none, 1));
    fprintf('  %-18s no valid ranger at %4d of %4d poses', cov.cases{c}, nnz(none), numel(none));
    if ~isempty(xs_none)
        fprintf(' (x = %.2f-%.2f m)', min(xs_none), max(xs_none));
    end
    no_beside = all(cov.beside{c} == 0, 1);
    if any(no_beside)
        fprintf('; no ranger beside the container for x >= %.2f m', min(cov.xs(no_beside)));
    end
    fprintf('; clamped at %d poses; LiDAR blind at %d poses\n', nnz(cov.clamp{c}), nnz(~cov.lid_ok{c}));
end

for c = 1:numel(res)
    lg = res(c).out.log;
    fprintf('Run %d (%s): %.1f s, %d scans, scan rate %.2f Hz, paint %.0f %%, clamped readings %d,\n', ...
            c, res(c).name, lg.t(end), numel(res(c).out.scans.t), res(c).sr.lid_rate, ...
            100 * res(c).sr.paint_refl, res(c).n_clamp);
    fprintf('   valid points per scan %d-%d, LiDAR rear-gap skew %+.1f to %+.1f cm (bound %.1f cm)\n', ...
            min(res(c).out.scans.n_valid), max(res(c).out.scans.n_valid), ...
            100 * min(res(c).skew), 100 * max(res(c).skew), 100 * res(c).skew_bound);
    fprintf('   ranger gap |err|: flat side max %.1f cm (%d readings); within 0.2 m of an end max %.1f cm (%d readings, beam sees the end face)\n', ...
            100 * max([0; abs(res(c).e_gap(:))]), numel(res(c).e_gap), ...
            100 * max([0; abs(res(c).e_end(:))]), numel(res(c).e_end));
end
fprintf('Environment effects (rain, fog, night, multipath) are not modelled yet (O8): k_env = %g.\n', p.env.k_env);

%% 10. Figures
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

fig = figure('Visible', 'off', 'Position', [100 100 1200 900]);
subplot(3, 2, 1);
histogram(100 * er, 60, 'Normalization', 'pdf');  hold on;
xline(100 * [-1, 1] * p.rng.worst_case_err, 'r--', 'LineWidth', 1.2);  hold off;
grid on;  xlabel('ranger error (cm)');  ylabel('pdf');
title(sprintf('Still container: TF-Luna, sigma %.2f cm, max %.2f cm', 100 * st.rng(4), 100 * st.rng(1)));
subplot(3, 2, 2);
histogram(100 * el, 60, 'Normalization', 'pdf');  hold on;
xline(100 * [-1, 1] * p.lid.worst_case_err, 'r--', 'LineWidth', 1.2);  hold off;
grid on;  xlabel('LiDAR point error (cm)');  ylabel('pdf');
title(sprintf('Still container: RPLIDAR S3, sigma %.2f cm, max %.2f cm', 100 * st.lid(4), 100 * st.lid(1)));

lg = res(2).out.log;  S = res(2).out.scans;
subplot(3, 2, 3);
err = 100 * (lg.rng_range - lg.lat_gap_rng);
plot(lg.t, err, '.', 'MarkerSize', 3);  hold on;
yline(100 * [-1, 1] * p.rng.worst_case_err, 'r--');  hold off;
grid on;  xlabel('t (s)');  ylabel('measured - true gap (cm)');
title('Run 2 rangers (clamped readings show as the +ve tail at the end)');
legend(arrayfun(@(i) sprintf('L%d', i), 1:p.rng.n, 'UniformOutput', false), 'Location', 'best');
subplot(3, 2, 4);
plot(S.t, 100 * res(2).skew, '.-');  hold on;
yline(100 * res(2).skew_bound, 'r--');  hold off;
grid on;  xlabel('t (s)');  ylabel('min x of points - true rear gap (cm)');
title('Run 2 LiDAR rear gap at scan time (scan skew)');
subplot(3, 2, 5);
plot(S.t, S.n_valid, '.-');  hold on;
yline(p.lid.min_valid_points, 'r--');  hold off;
grid on;  xlabel('t (s)');  ylabel('valid points per scan');
title('Run 2 LiDAR valid points (fault limit 1,000)');
subplot(3, 2, 6);
j = round(numel(S.t) / 2);  m = ~isnan(S.range(j, :));
o = [bay.lid_x, bay.lid_y];
xy = o + double(S.range(j, m))' .* [cos(double(S.angle(j, m)))', sin(double(S.angle(j, m)))'];
k = S.k(j);
g = container_geometry(struct('x', lg.x(k), 'y', lg.y(k), 'psi', lg.psi(k), 'gamma', 0), res(2).out.run.L, p);
hold on;
plot([bay.bldg_x_back, bay.wall_x(2)], bay.wall_y, 'k-', 'LineWidth', 3);
plot(bay.bldg_x_back * [1 1], bay.platform_y_range, 'k-', 'LineWidth', 3);
plot(bay.platform_x * [1 1], bay.platform_y_range, 'k:', 'LineWidth', 1.5);
plot(g.outline(:, 1), g.outline(:, 2), 'b-', 'LineWidth', 1.5);
plot(xy(:, 1), xy(:, 2), 'r.', 'MarkerSize', 4);
plot(o(1), o(2), 'kd', 'MarkerFaceColor', 'c', 'MarkerSize', 8);
plot(bay.rng_x, bay.rng_y, 'ks', 'MarkerFaceColor', 'y', 'MarkerSize', 7);
hold off;  axis equal;  grid on;  box on;
xlim([bay.bldg_x_back - 0.5, p.site.bay_length]);  ylim([-0.5, 4]);
xlabel('x (m)');  ylabel('y (m)');
title(sprintf('Run 2 scan ending t = %.2f s (%d valid points)', S.t(j), S.n_valid(j)));
f_out = fullfile(res_dir, 'S4_realistic_sensors.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

fig2 = figure('Visible', 'off', 'Position', [100 100 1200 800]);
for c = 1:numel(cov.cases)
    subplot(2, 2, c);
    imagesc(cov.xs, cov.gaps, cov.n_rng{c});  axis xy;  hold on;
    caxis([0, p.rng.n]);  colormap(gca, parula(p.rng.n + 1));  cb = colorbar;
    cb.Label.String = 'rangers with a valid reading';
    [gy, gx] = find(~cov.lid_ok{c});
    plot(cov.xs(gx), cov.gaps(gy), 'rx', 'MarkerSize', 5);
    [gy, gx] = find(cov.clamp{c});
    plot(cov.xs(gx), cov.gaps(gy), 'w.', 'MarkerSize', 6);
    yline(p.rng.needed_reach, 'w--');
    hold off;
    xlabel('rear-corner x (m)');  ylabel('lateral gap at rear corner (m)');
    title(sprintf('%s (x: LiDAR blind, dot: clamped)', cov.cases{c}));
end
f_out = fullfile(res_dir, 'S4_coverage_map.png');
print(fig2, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 4 check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));


function v = local_pct(x, q)
% q-quantile of x without the Statistics Toolbox (nearest rank).
x = sort(x(:));
v = x(max(1, ceil(q * numel(x))));
end
