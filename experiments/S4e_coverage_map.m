% S4e_coverage_map  Build step 4e check: sensor coverage and reach (O5, CA2 §6.5).
%   A still container (20 ft and 40 ft) is placed at every pose of a grid: rear
%   near corner x_r = 0.05-16 m, yaw -3 to +3 deg, lateral gap 0.5-1.7 m (0.5 = docked, D9). The
%   realistic sensor models (nominal: no random error, 12 % paint) report what
%   they see. Errors never change validity (4b, 4d), so this is enough for coverage.
%   Inputs: none. Outputs: PASS/FAIL table; results/S4e_coverage_map.png,
%   results/S4e_sweeps.png, results/S4e_blind_positions.csv. Stops with an
%   error if any check fails.
%   Checks:
%     A  CA2 §6.5 ranger rule x_r <= x_i <= x_r + L; 20 ft = L1-L3, 40 ft = L1-L4;
%        beyond 11 m no ranger
%     B  ranger holes: only at a slanted container end, widths = hand formula
%     C  LiDAR rear face and rear corner: hand numbers at 16 m; seen everywhere
%        that matters
%     D  point nearest the wall: measured for yaw >= 0; front-end shortfall for yaw < 0
%     E  S5 signal-floor sweep (LiDAR 13.5/15/16.5 m, TF-Luna 2.25/2.5/2.75 m at 10 %)
%     F  S3 paint sweep (10/12/50/90 %)
%   Run time: about 3 min in Octave.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
p.sens.lid_perfect = false;  p.sens.rng_perfect = false;
sr = sensor_realisation(p, 'nominal');      % no error terms, paint 12 %
Ls = [p.veh.container_len_20ft, p.veh.container_len_40ft];
ft = [20, 40];
W = p.veh.container_width;
xi = p.rng.x;
o = [p.lid.x, p.lid.y];
dstep = p.lid.ang_res_deg;
tol = p.cov.seen_tol;                       % 7 cm
spot = p.rng.needed_reach * tan(p.rng.beam / 2);   % beam half-spot at 1.7 m: 2.97 cm
X = p.cov.x_r;  Y = p.cov.yaw_deg;  LAT = p.cov.lat;
iy0 = find(Y == 0);  il0 = 1;               % yaw 0, docked lateral gap 0.5 m (D9)
ix16 = numel(X);                            % x_r = 16 m
rows = {};   % {name, expected, model, tol}
t0 = tic;

%% 1. Main maps
fprintf('Coverage maps: %d poses per container ...\n', numel(X) * numel(Y) * numel(LAT));
M = cell(1, 2);
for c = 1:2
    M{c} = coverage_map(p, Ls(c), X, Y, LAT, sr);
end
fprintf('Fine scan of container ends ...\n');
H = [coverage_holes(p, Ls(1), Y, LAT, sr); coverage_holes(p, Ls(2), Y, LAT, sr)];

%% A. CA2 §6.5 ranger rule
% A ranger at x_i sees the container while x_r <= x_i <= x_r + L. At yaw 0 the
% model must agree everywhere except within the beam half-spot (<= 3 cm at
% 1.7 m) of an end, where the 2 deg beam decides.
for c = 1:2
    v = squeeze(M{c}.rng_valid(:, iy0, :, :));        % [x, lat, ranger]
    ru = squeeze(M{c}.rng_rule(:, iy0, :, :));
    near_end = false(numel(X), 1, 4);
    for i = 1:4
        near_end(:, 1, i) = abs(X(:) - xi(i)) <= spot | abs(X(:) + Ls(c) - xi(i)) <= spot;
    end
    cmp = repmat(near_end, [1, numel(LAT), 1]) == 0;
    rows(end+1, :) = {sprintf('A  %d ft yaw 0: model vs §6.5 rule, mismatches', ft(c)), 0, nnz(v(cmp) ~= ru(cmp)), 0}; %#ok<SAGROW>
end
% Docked (x_r = 0.05 m, yaw 0, docked gap 0.5 m, D9): L1..L4 valid as a 4-digit code.
code = @(v) sum(v(:)' .* [1000 100 10 1]);
rows(end+1, :) = {'A  20 ft docked: L1-L4 valid (code 1110)', 1110, code(squeeze(M{1}.rng_valid(1, iy0, il0, :))), 0};
rows(end+1, :) = {'A  40 ft docked: L1-L4 valid (code 1111)', 1111, code(squeeze(M{2}.rng_valid(1, iy0, il0, :))), 0};
% Beyond 11 m (rear gap > 11 m + half spot): no ranger, at any yaw or gap.
for c = 1:2
    far = M{c}.rear_gap > xi(end) + spot & M{c}.reachable == 1;
    n_far = 0;
    for i = 1:4
        vi = M{c}.rng_valid(:, :, :, i);
        n_far = n_far + nnz(vi(far) == 1);
    end
    rows(end+1, :) = {sprintf('A  %d ft rear gap > 11 m: ranger readings', ft(c)), 0, n_far, 0}; %#ok<SAGROW>
end

%% B. Ranger holes (needed but invalid)
n_ph = 0;  n_out = 0;
for c = 1:2
    n_ph = n_ph + nnz(M{c}.rng_phantom == 1);
    [ix, iy, il, ir] = ind2sub(size(M{c}.rng_hole), find(M{c}.rng_hole == 1));
    for k = 1:numel(ix)
        x = X(ix(k));  ps = deg2rad(Y(iy(k)));  s = abs(sin(ps));
        if ps > 0                            % rear face slant: x_r in [x_i, x_i + W sin]
            inz = x >= xi(ir(k)) - spot && x <= xi(ir(k)) + W * s + spot;
        elseif ps < 0                        % front face slant
            xc = xi(ir(k)) - Ls(c) * cos(ps);
            inz = x >= xc - W * s - spot && x <= xc + spot;
        else
            inz = false;
        end
        n_out = n_out + ~inz;
    end
end
rows(end+1, :) = {'B  phantom readings (no container in beam)', 0, n_ph, 0};
rows(end+1, :) = {'B  holes away from a slanted end (reach)', 0, n_out, 0};
rows(end+1, :) = {'B  fine scan: max |width - hand| (m)', 0, max(abs(H(:, 6) - H(:, 7))), spot};
rows(end+1, :) = {'B  yaw 0: total hole width (m)', 0, sum(H(H(:, 2) == 0, 6)), 0};
% Largest hole: yaw 3 deg, gap <= d*: hand tan(3)(1.7 - d*), d* = sqrt(rho sin3 / sig_ref).
dstar3 = sqrt(sr.paint_refl * sind(3) / p.rng.sig_ref);
w3 = tand(3) * (p.rng.needed_reach - dstar3);
rows(end+1, :) = {'B  largest hole (m), hand tan3 (1.7 - d*)', w3, max(H(:, 6)), spot};

%% C. LiDAR rear face and rear corner
% Hand at x_r = 16 m, yaw 0, docked gap LAT(1) (0.5 m, D9). The rear face runs
% from the near corner (y = LAT(1)) to the far corner (y = LAT(1) + W). Seen
% from the post, the near corner is at thc0 = atan((LAT(1) - 0.30)/16) = +0.716
% deg and the far corner at 9.36 deg (signal limit 10.77 deg is further). The
% face samples are the 0.1125 deg grid angles between them: steps 7..83 = 77
% points. The first sample, ceil(thc0/step) = 7 steps = 0.7875 deg, sits at
% y = 0.30 + 16 tan(0.7875 deg) = 0.5199, so the corner reads 1.99 cm high.
thc0 = atand((LAT(1) - o(2)) / 16);
thf0 = min(atand((LAT(1) + p.veh.container_width - o(2)) / 16), ...
           acosd((p.lid.sig_ref * 16^2 / sr.paint_refl)^(1/3)));
n0 = floor(thf0 / dstep) - ceil(thc0 / dstep) + 1;
lbl0 = sprintf('C  16 m, yaw 0, %.3g m: ', LAT(1));
rows(end+1, :) = {[lbl0 'rear-face points'], n0, M{2}.n_rear(ix16, iy0, il0), 0};
ce = o(2) + 16 * tand(ceil(thc0 / dstep) * dstep) - LAT(1);
rows(end+1, :) = {[lbl0 'corner error (m)'], ce, M{2}.corner_err(ix16, iy0, il0), 1e-9};
rows(end+1, :) = {'C  16 m, yaw 0: rear gap error (m)', 0, M{2}.rear_err(ix16, iy0, il0), 1e-9};
% Hand at 16 m, gap 1.7 m: face y from 1.7 m, ray angle th: r = 16/cos(th),
% cos(inc) = cos(th); valid while 0.12 cos^3(th) / 16^2 >= sig_ref.
thc = atand((LAT(end) - o(2)) / 16);                          % 5.00 deg, corner
thm = acosd((p.lid.sig_ref * 16^2 / sr.paint_refl)^(1/3));    % 10.77 deg, signal limit
n17 = floor(thm / dstep) - ceil(thc / dstep) + 1;
il17 = numel(LAT);
rows(end+1, :) = {sprintf('C  16 m, 1.7 m: rear points (hand %.1f-%.1f deg)', thc, thm), n17, M{2}.n_rear(ix16, iy0, il17), 0};
ce17 = o(2) + 16 * tand(ceil(thc / dstep) * dstep) - LAT(end);
rows(end+1, :) = {'C  16 m, 1.7 m: corner error (m)', ce17, M{2}.corner_err(ix16, iy0, il17), 1e-9};
for c = 1:2
    r = M{c}.reachable == 1;
    rows(end+1, :) = {sprintf('C  %d ft rear gap >= 1 m: rear not seen', ft(c)), 0, ...
                      nnz(r & M{c}.rear_gap >= p.thr.rear_stop & M{c}.rear_seen == 0), 0}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('C  %d ft rear gap > 11 m: corner not seen', ft(c)), 0, ...
                      nnz(r & M{c}.rear_gap > xi(end) & M{c}.corner_seen == 0), 0}; %#ok<SAGROW>
    yp = repmat(reshape(Y >= 0, 1, []), [numel(X), 1, numel(LAT)]);
    rows(end+1, :) = {sprintf('C  %d ft yaw >= 0: corner not seen', ft(c)), 0, ...
                      nnz(r & yp & M{c}.corner_seen == 0), 0}; %#ok<SAGROW>
end

%% D. Point nearest the wall
% Yaw >= 0: the nearest point is the rear near corner, which the LiDAR sees.
% Yaw < 0: it is the front near corner. Beyond 11 m only the rear corner is
% measured, L sin|psi| further out: shortfall = L sin|psi| exactly.
for c = 1:2
    r = M{c}.reachable == 1;
    yp = repmat(reshape(Y >= 0, 1, []), [numel(X), 1, numel(LAT)]);
    rows(end+1, :) = {sprintf('D  %d ft yaw >= 0: nearest point unmeasured', ft(c)), 0, nnz(r & yp & M{c}.lat_blind == 1), 0}; %#ok<SAGROW>
    ys = repmat(reshape(Ls(c) * abs(sind(Y)), 1, []), [numel(X), 1, numel(LAT)]);
    k = r & ~yp & M{c}.rear_gap > xi(end);
    rows(end+1, :) = {sprintf('D  %d ft yaw < 0, > 11 m: shortfall - L sin|psi|', ft(c)), 0, max(abs(M{c}.shortfall(k) - ys(k))), 1e-9}; %#ok<SAGROW>
end

%% E. S5 signal-floor sweep (Guide §9 #7; span A26)
% LiDAR: floor = 10 % square-on at R10. Reach at 12 % = R10 sqrt(1.2); the rear
% corner is lost where x_r passes it. Run on the 40 ft container (the rear face
% is the same for both lengths).
fprintf('S5 and S3 sweeps ...\n');
R10s = p.cov.s5_lid_R10;
S5 = struct('R10', R10s, 'last', NaN(size(R10s)), 'hand', NaN(size(R10s)), 'reach', NaN(size(R10s)), 'nblind', NaN(size(R10s)));
for j = 1:numel(R10s)
    q = p;  q.lid.range_at_10pct = R10s(j);  q.lid.sig_ref = q.lid.refl_ref / R10s(j)^2;
    Mq = coverage_map(q, Ls(2), X, Y, LAT([1 end]), sr, 'lid');
    seen = Mq.corner_seen(:, iy0, 1) == 1;
    S5.last(j) = last_true_run(X, seen);
    S5.reach(j) = R10s(j) * sqrt(sr.paint_refl / q.lid.refl_ref);
    S5.hand(j) = min(X(end), S5.reach(j));
    S5.nblind(j) = nnz(Mq.reachable == 1 & Mq.rear_gap >= p.thr.rear_stop & Mq.rear_seen == 0);
    rows(end+1, :) = {sprintf('E  LiDAR floor at %.1f m: last x_r with corner', R10s(j)), S5.hand(j), S5.last(j), X(2) - X(1)}; %#ok<SAGROW>
end
% TF-Luna: floor = 10 % at R10. d* = R10 sqrt(rho sin|psi| / 0.1). Hole widths
% against the same hand formula, and no reach holes (needed 1.7 m < 12 % reach).
R10r = p.cov.s5_rng_R10;
S5r = struct('R10', R10r, 'H', {cell(size(R10r))}, 'nout', NaN(size(R10r)));
for j = 1:numel(R10r)
    q = p;  q.rng.sig_ref = q.rng.refl_ref / R10r(j)^2;
    if j == 2
        Hq = H;                                            % the main floor, already scanned
    else
        Hq = [coverage_holes(q, Ls(1), Y, LAT, sr); coverage_holes(q, Ls(2), Y, LAT, sr)];
    end
    S5r.H{j} = Hq;
    rows(end+1, :) = {sprintf('E  ranger floor %.2f m: max |width - hand| (m)', R10r(j)), 0, max(abs(Hq(:, 6) - Hq(:, 7))), spot}; %#ok<SAGROW>
    % Reach holes on a coarser grid (yaw -3/0/3): any hole must be at an end.
    nout = 0;
    for c = 1:2
        Mq = coverage_map(q, Ls(c), X, [-3 0 3], LAT, sr, 'rng');
        [ix, iy, ~, ir] = ind2sub(size(Mq.rng_hole), find(Mq.rng_hole == 1));
        for k = 1:numel(ix)
            ps = deg2rad(Mq.yaw_deg(iy(k)));
            ends = [xi(ir(k)), xi(ir(k)) - Ls(c) * cos(ps)];
            nout = nout + (min(abs(X(ix(k)) - ends)) > W * abs(sin(ps)) + spot);
        end
    end
    S5r.nout(j) = nout;
    rows(end+1, :) = {sprintf('E  ranger floor %.2f m: reach holes', R10r(j)), 0, nout, 0}; %#ok<SAGROW>
end

%% F. S3 paint sweep
% LiDAR: last x_r with the corner = min(16, 15 sqrt(rho / 0.10)). Rangers:
% hole widths against the hand formula (d* grows with sqrt(rho)).
PA = p.cov.s3_paint;
S3 = struct('paint', PA, 'last', NaN(size(PA)), 'hand', NaN(size(PA)), 'reach', NaN(size(PA)), 'wmax', NaN(size(PA)), 'whand', NaN(size(PA)));
for j = 1:numel(PA)
    s2 = sr;  s2.paint_refl = PA(j);
    Mq = coverage_map(p, Ls(2), X, 0, LAT(1), s2, 'lid');
    S3.last(j) = last_true_run(X, Mq.corner_seen(:, 1, 1) == 1);
    S3.reach(j) = min(p.lid.dist_limit_max, p.lid.range_at_10pct * sqrt(PA(j) / p.lid.refl_ref));
    S3.hand(j) = min(X(end), S3.reach(j));
    rows(end+1, :) = {sprintf('F  paint %2.0f %%: last x_r with corner', 100 * PA(j)), S3.hand(j), S3.last(j), X(2) - X(1)}; %#ok<SAGROW>
    Hq = coverage_holes(p, Ls(2), [1 2 3], LAT(1), s2);
    S3.wmax(j) = max(Hq(:, 6));  S3.whand(j) = max(Hq(:, 7));
    rows(end+1, :) = {sprintf('F  paint %2.0f %%: max |hole - hand| (m)', 100 * PA(j)), 0, max(abs(Hq(:, 6) - Hq(:, 7))), spot}; %#ok<SAGROW>
end

%% Print
fprintf('\nStep 4e coverage map (O5)   (%s)\n', p.version);
fprintf('Grid: x_r %.2f-%.0f m (%d), yaw %d to %d deg, gaps %s m. Paint %.0f %%, nominal sensors.\n', ...
        X(1), X(end), numel(X), Y(1), Y(end), mat2str(LAT), 100 * sr.paint_refl);
fprintf('"Seen" = sampling error <= %.0f cm (R3 15 cm - LiDAR worst case %.0f cm).\n', 100 * tol, 100 * p.lid.worst_case_err_ca4);
fprintf('%-50s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 90));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};
    pass = abs(dv) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-50s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 90));

% Which sensors cover the side, by rear position (yaw 0, docked gap).
fprintf('\nO5 coverage by rear position (yaw 0, gap %.3g m, 12 %% paint):\n', LAT(1));
for c = 1:2
    V = squeeze(M{c}.rng_valid(:, iy0, il0, :)) == 1;            % [x, 4]
    key = V * [8; 4; 2; 1];
    key = key + 16 * (M{c}.corner_seen(:, iy0, il0) == 1);
    b = [1; find(diff(key) ~= 0) + 1];  e = [b(2:end) - 1; numel(X)];
    fprintf('  %d ft:\n', ft(c));
    for k = 1:numel(b)
        nm = sprintf('L%d ', find(V(b(k), :)));
        if isempty(find(V(b(k), :), 1)), nm = 'no ranger '; end
        if key(b(k)) >= 16, nm = [nm, '+ LiDAR corner']; else, nm = [nm, '(no LiDAR corner)']; end
        fprintf('    x_r %5.2f - %5.2f m : %s\n', X(b(k)), X(e(k)), nm);
    end
end

% Ranger holes: widths and how long they last.
fprintf('\nRanger holes at a slanted container end (needed <= 1.7 m but invalid), 12 %% paint:\n');
fprintf('  %-6s', 'yaw');  fprintf('  gap %4.2f m', LAT);  fprintf('   (model width, cm)\n');
for y = [1 2 3]
    fprintf('  %+d deg', y);
    for il = 1:numel(LAT)
        k = abs(H(:, 2)) == y & H(:, 3) == LAT(il);
        fprintf('  %10.0f', 100 * max(H(k, 6)));
    end
    fprintf('\n');
end
fprintf('  Largest %.0f cm lasts %.0f ms at 4 km/h and %.0f ms at 1 km/h (ranger frame 10 ms, N = 4 average 40 ms).\n', ...
        100 * max(H(:, 6)), 1000 * max(H(:, 6)) / p.drv.approach_speed, 1000 * max(H(:, 6)) / p.drv.crawl_speed);
fprintf('  Whole invalid stretch (incl. beyond 1.7 m) at 3 deg: W sin3 = %.1f cm = %.0f ms at 4 km/h, %.0f ms at 1 km/h.\n', ...
        100 * W * sind(3), 1000 * W * sind(3) / p.drv.approach_speed, 1000 * W * sind(3) / p.drv.crawl_speed);

% LiDAR rear-face points.
fprintf('\nLiDAR rear-face points (rear gap >= 1 m, all yaw and gaps): ');
for c = 1:2
    r = M{c}.reachable == 1 & M{c}.rear_gap >= p.thr.rear_stop;
    fprintf('%d ft min %d / max %d;  ', ft(c), min(M{c}.n_rear(r)), max(M{c}.n_rear(r)));
end
fprintf('cluster needs %d.\n', p.proc.lid_cluster_min);
fprintf('Largest LiDAR corner error where seen: %.1f cm; rear gap error: %.1f cm.\n', ...
        100 * max([M{1}.corner_err(M{1}.corner_seen == 1); M{2}.corner_err(M{2}.corner_seen == 1)]), ...
        100 * max([M{1}.rear_err(M{1}.rear_seen == 1); M{2}.rear_err(M{2}.rear_seen == 1)]));

% Sweeps.
fprintf('\nS5 LiDAR floor (12 %% paint): ');
for j = 1:numel(R10s)
    fprintf('%.1f m -> corner to x_r %.2f m (hand %.2f), %d blind poses;  ', R10s(j), S5.last(j), S5.hand(j), S5.nblind(j));
end
fprintf('\n   Darkest paint seen at 16.3 m: ');
fprintf('%.1f m -> %.1f %%;  ', [R10s; 100 * p.lid.refl_ref * (p.lid.needed_reach ./ R10s).^2]);
fprintf('\nS5 ranger floor (12 %% paint): ');
for j = 1:numel(R10r)
    fprintf('%.2f m -> largest hole %.0f cm, reach holes %d;  ', R10r(j), 100 * max(S5r.H{j}(:, 6)), S5r.nout(j));
end
fprintf('\nS3 paint: ');
for j = 1:numel(PA)
    fprintf('%2.0f %% -> corner to x_r %.2f m, largest ranger hole %.0f cm;  ', 100 * PA(j), S3.last(j), 100 * S3.wmax(j));
end
fprintf('\n');

%% Blind positions list (CSV)
% Types: rear   = rear face not measured (< 5 points or error > 7 cm)
%        corner = rear near corner not measured (rear face is)
%        nearest= the point nearest the wall is > 7 cm closer than anything measured
%        ranger = a ranger has no valid reading where it is needed (fine scan)
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
fid = fopen(fullfile(res_dir, 'S4e_blind_positions.csv'), 'w');
fprintf(fid, 'type,container_ft,yaw_deg,lat_gap_m,ranger,x_r_from_m,x_r_to_m,rear_gap_from_m,rear_gap_to_m,max_shortfall_m\n');
nb = struct('rear', 0, 'corner', 0, 'nearest', 0, 'ranger', 0);
min_rg = struct('rear', Inf, 'corner', Inf);  max_rg = struct('rear', -Inf, 'corner', -Inf);
for c = 1:2
    r = M{c}.reachable == 1;
    F.rear    = r & M{c}.rear_blind == 1;
    F.corner  = r & M{c}.rear_blind == 0 & M{c}.corner_seen == 0;
    F.nearest = r & M{c}.lat_blind == 1;
    for tname = {'rear', 'corner', 'nearest'}
        tn = tname{1};
        for iy = 1:numel(Y)
            for il = 1:numel(LAT)
                RR = bool_runs(F.(tn)(:, iy, il));
                for k = 1:size(RR, 1)
                    a = RR(k, 1);  b = RR(k, 2);
                    sf = max(M{c}.shortfall(a:b, iy, il));
                    fprintf(fid, '%s,%d,%d,%.3f,,%.2f,%.2f,%.3f,%.3f,%.3f\n', tn, ft(c), Y(iy), LAT(il), ...
                            X(a), X(b), M{c}.rear_gap(a, iy, il), M{c}.rear_gap(b, iy, il), sf);
                    nb.(tn) = nb.(tn) + 1;
                    if isfield(min_rg, tn)
                        min_rg.(tn) = min(min_rg.(tn), M{c}.rear_gap(a, iy, il));
                        max_rg.(tn) = max(max_rg.(tn), M{c}.rear_gap(b, iy, il));
                    end
                end
            end
        end
    end
end
for k = find(H(:, 6) > 0)'
    fprintf(fid, 'ranger,%d,%d,%.3f,L%d,%.2f,%.2f,,,\n', round(H(k, 1) / 0.3048), H(k, 2), H(k, 3), H(k, 4), H(k, 8), H(k, 9));
    nb.ranger = nb.ranger + 1;
end
fclose(fid);
fprintf('\nBlind positions written to results/S4e_blind_positions.csv:\n');
fprintf('  rear    %3d stretches (rear gap %.2f-%.2f m: all below the 1.0 m stop)\n', nb.rear, min_rg.rear, max_rg.rear);
fprintf('  corner  %3d stretches (rear gap %.2f-%.2f m)\n', nb.corner, min_rg.corner, max_rg.corner);
fprintf('  nearest %3d stretches (all yaw < 0: front end nearest the wall; shortfall up to %.0f cm)\n', ...
        nb.nearest, 100 * max([M{1}.shortfall(M{1}.lat_blind == 1); M{2}.shortfall(M{2}.lat_blind == 1)]));
fprintf('  ranger  %3d holes (slanted container end, <= %.0f cm each)\n', nb.ranger, 100 * max(H(:, 6)));
fprintf('Run time %.0f s.\n', toc(t0));

%% Figure 1: coverage map
fig = figure('Visible', 'off', 'Position', [60 60 1500 820]);
cm_r = [0.90 0.90 0.90; 0.30 0.69 0.29; 0.89 0.10 0.11];            % not beside / valid / hole
cm_b = [1 1 1; 0.30 0.69 0.29; 0.55 0.75 0.95; 1.00 0.60 0.10; 0.89 0.10 0.11];
for c = 1:2
    % (a) which ranger sees the side
    subplot(2, 3, 3 * (c - 1) + 1);
    S = zeros(4, numel(X));
    for i = 1:4
        bes = ~isnan(M{c}.rng_truth(:, iy0, il0, i))';
        S(i, :) = bes .* (1 + (M{c}.rng_hole(:, iy0, il0, i)' == 1));
    end
    imagesc(X, 1:4, S, [0 2]);  colormap(gca, cm_r);
    hold on;
    for i = 1:4
        a = max(X(1), xi(i) - Ls(c));  b = min(X(end), xi(i));
        if a < b, plot([a b], [i i], 'k-', 'LineWidth', 1.5); end
    end
    patch([xi(end) X(end) X(end) xi(end)], [0.5 0.5 4.5 4.5], [0.55 0.75 0.95], ...
          'FaceAlpha', 0.35, 'EdgeColor', 'none');
    text(xi(end) + 0.3, 2.5, 'LiDAR only', 'Color', [0 0.25 0.6], 'FontWeight', 'bold');
    hold off;
    set(gca, 'YTick', 1:4, 'YTickLabel', {'L1', 'L2', 'L3', 'L4'}, 'YDir', 'normal');
    xlabel('rear corner x_r (m)');
    title(sprintf('%d ft, yaw 0, gap %.3g m: green = ranger reads; black = §6.5 rule', ft(c), LAT(1)));

    % (b) LiDAR rear-face points
    subplot(2, 3, 3 * (c - 1) + 2);
    hold on;
    cols = [0.85 0.33 0.10; 0 0 0; 0 0.45 0.74];
    yy = [-3 0 3];  lh = [];
    for j = 1:3
        iy = find(Y == yy(j));
        lh(end+1) = plot(X, M{c}.n_rear(:, iy, 1), '-', 'Color', cols(j, :)); %#ok<SAGROW>
        plot(X, M{c}.n_rear(:, iy, end), '--', 'Color', cols(j, :));
    end
    plot(X([1 end]), p.proc.lid_cluster_min * [1 1], 'r:', 'LineWidth', 1.5);
    hold off;  set(gca, 'YScale', 'log');  grid on;  box on;  ylim([1 3000]);
    xlabel('rear corner x_r (m)');  ylabel('valid rear-face points per scan');
    legend(lh, {'yaw -3', 'yaw 0', 'yaw +3'}, 'Location', 'northeast');
    title(sprintf('%d ft LiDAR rear face (solid %.3g m, dashed %.3g m); red = 5', ft(c), LAT(1), LAT(end)));

    % (c) blind map, worst over the lateral gaps
    subplot(2, 3, 3 * (c - 1) + 3);
    B = zeros(numel(X), numel(Y));
    for iy = 1:numel(Y)
        for ix = 1:numel(X)
            cl = 0;
            for il = 1:numel(LAT)
                if M{c}.reachable(ix, iy, il) ~= 1, continue; end
                rg = any(M{c}.rng_used(ix, iy, il, :) == 1);
                if M{c}.rear_blind(ix, iy, il) == 1 || M{c}.corner_seen(ix, iy, il) == 0
                    v = 4;
                elseif M{c}.lat_blind(ix, iy, il) == 1
                    v = 3;
                elseif rg
                    v = 1;
                else
                    v = 2;
                end
                cl = max(cl, v);
            end
            B(ix, iy) = cl;
        end
    end
    imagesc(X, Y, B', [0 4]);  colormap(gca, cm_b);  set(gca, 'YDir', 'normal');
    ylabel('yaw (deg)');
    xlabel('x_r (m).  Green rangers + LiDAR, blue LiDAR only, orange nearest point not seen, red rear not seen', 'FontSize', 7);
    title(sprintf('%d ft blind map (worst of the 5 lateral gaps)', ft(c)));
    end
print(fig, fullfile(res_dir, 'S4e_coverage_map.png'), '-dpng', '-r110');
close(fig);

%% Figure 2: sweeps
fig = figure('Visible', 'off', 'Position', [60 60 1500 450]);
subplot(1, 3, 1);                            % hole width vs yaw and gap
hold on;  cols = lines(numel(LAT));  lh = [];
for il = 1:numel(LAT)
    wm = zeros(size(Y));  wh = zeros(size(Y));
    for iy = 1:numel(Y)
        k = H(:, 2) == Y(iy) & H(:, 3) == LAT(il);
        wm(iy) = max(H(k, 6));  wh(iy) = max(H(k, 7));
    end
    lh(end+1) = plot(Y, 100 * wm, 'o', 'Color', cols(il, :), 'MarkerFaceColor', cols(il, :)); %#ok<SAGROW>
    plot(Y, 100 * wh, '-', 'Color', cols(il, :));
end
hold off;  grid on;  box on;
xlabel('yaw (deg)');  ylabel('ranger hole width (cm)');
legend(lh, arrayfun(@(v) sprintf('gap %.2f m', v), LAT, 'UniformOutput', false), 'Location', 'north');
title('Ranger holes at a slanted end: model (dots), hand (lines)');

subplot(1, 3, 2);                            % S5 ranger floor
hold on;  cols = [0.85 0.33 0.10; 0 0 0; 0 0.45 0.74];  lh = [];
for j = 1:numel(R10r)
    Hq = S5r.H{j};  wm = zeros(size(Y));  wh = zeros(size(Y));
    for iy = 1:numel(Y)
        k = Hq(:, 2) == Y(iy) & Hq(:, 3) == LAT(1);
        wm(iy) = max(Hq(k, 6));  wh(iy) = max(Hq(k, 7));
    end
    lh(end+1) = plot(Y, 100 * wm, 'o', 'Color', cols(j, :), 'MarkerFaceColor', cols(j, :)); %#ok<SAGROW>
    plot(Y, 100 * wh, '-', 'Color', cols(j, :));
end
hold off;  grid on;  box on;
xlabel('yaw (deg)');  ylabel(sprintf('ranger hole width (cm), gap %.3g m', LAT(1)));
legend(lh, arrayfun(@(v) sprintf('floor at %.2f m (10 %%)', v), R10r, 'UniformOutput', false), 'Location', 'north');
title('S5: TF-Luna signal floor');

subplot(1, 3, 3);                            % S5 LiDAR floor and S3 paint
hold on;
xx = linspace(10, 40, 100);
plot(xx, min(xx, X(end)), 'k-');
plot(S5.reach, S5.last, 'bs', 'MarkerFaceColor', 'b', 'MarkerSize', 8);
plot(S3.reach, S3.last, 'o', 'Color', [0.85 0.33 0.10], 'MarkerSize', 10, 'LineWidth', 1.5);
for j = 1:numel(R10s)
    dy = [-0.35, -0.35, -0.6];
    text(S5.reach(j) + 0.4, S5.last(j) + dy(j), sprintf('floor %.1f m', R10s(j)), 'Color', 'b', 'FontSize', 8);
end
for j = 1:numel(PA)
    text(min(S3.reach(j), 38) + 0.4, S3.last(j) + 0.35, sprintf('%.0f %%', 100 * PA(j)), 'Color', [0.85 0.33 0.10], 'FontSize', 8);
end
plot([10 40], p.lid.needed_reach * [1 1], 'r:');
hold off;  grid on;  box on;  xlim([10 40]);  ylim([12 17]);
xlabel('hand reach to a square-on rear face (m)');  ylabel('farthest x_r with corner seen (m)');
legend({'hand: min(reach, 16 m)', 'S5 floors (12 % paint)', 'S3 paint (floor 15 m)', 'needed 16.3 m'}, 'Location', 'southeast');
title('LiDAR: farthest rear position with the corner');
print(fig, fullfile(res_dir, 'S4e_sweeps.png'), '-dpng', '-r110');
close(fig);

if n_fail > 0
    error('S4e: %d check(s) failed.', n_fail);
end
fprintf('All %d checks passed.\n', size(rows, 1));

