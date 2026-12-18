function sc = lidar_model(G, bay, p, sr, ang_off)
% lidar_model  Slamtec RPLIDAR S3 on the platform post, one 360 deg scan (10 Hz).
%   Inputs:
%     G   container_geometry. Perfect sensors (step 3): one geometry, a snapshot.
%         Realistic (step 4c): either one geometry (a still container) or a
%         1 x n_time_slots array, G(j) = container pose at the middle of the
%         j-th 10 ms slot of the 100 ms rotation (built by simulate_run).
%     bay bay_geometry;  p default_params;  sr sensor_realisation (realistic only).
%     ang_off (optional, realistic only) angle-grid offset of this scan [rad].
%         If omitted it is drawn here (uniform within one step) when
%         sr.lid_errors_on, else 0. Tests pass it to rebuild the same scan
%         without errors.
%   Output sc (what the sensor sends: distance and angle per sample, no signal
%   strength, datasheet Fig. 1-4):
%     angle    1 x N [rad, anticlockwise from +x], grid + ang_off
%     ang_off  scalar [rad], this scan's grid offset (the sensor reports each angle)
%     range    1 x N [m], NaN = no usable return (sensor sends distance 0)
%     valid    1 x N logical
%     xy       K x 2 valid points in the bay frame
%     t_offset 1 x N [s] time of each sample relative to the end of the scan
%              (-0.1 ... 0). Known from the angle, so the monitor may use it.
%   Raw points only: the wall mask, median filter and clustering belong to the
%   monitor (monitor/preprocess.m, step 5).

N = p.lid.points_per_scan;
step = 2 * pi / N;                           % 0.1125 deg
if nargin < 5 || isempty(ang_off)
    ang_off = 0;
    if ~p.sens.lid_perfect && sr.lid_errors_on && p.lid.grid_offset
        % Step 4d (S8): the sample angles do not line up with the scene in the
        % same way every turn; draw a fresh offset within one step per scan.
        ang_off = step * rand;
    end
end
sc.ang_off = ang_off;
sc.angle = (0:N-1) * step + ang_off;         % 0.1125 deg grid (A23) + offset
dirs = [cos(sc.angle(:)), sin(sc.angle(:))];
o = [bay.lid_x, bay.lid_y];

T = p.lid.scan_period;

if p.sens.lid_perfect
    % ---- Step 3: snapshot of one pose, no reach limit, no building ----
    segs = scene_segments(G(end), bay);
    r = ray_cast(o, dirs, segs);
    sc.range = r';
    sc.valid = ~isnan(sc.range);
    sc.xy = o + sc.range(sc.valid)' .* dirs(sc.valid, :);
    sc.t_offset = zeros(1, N);
    return;
end

% ---- Step 4c: rotation timing, full building, reach vs reflectivity ----
% When is each sample taken? The beam starts each scan at the sensor's 0 deg
% (heading0, towards the building back face, D5) and turns clockwise, so
% angle in this frame decreases with time (rot_dir = -1, A23).
th0 = deg2rad(p.lid.heading0_deg);
phi = mod(p.lid.rot_dir * (sc.angle - th0), 2 * pi);   % sensor angle, 0..2pi
phi(phi > 2 * pi - 1e-9) = 0;                % round-off at the start angle: it is the first sample
tau = phi / (2 * pi) * T;                    % time since scan start [s]
sc.t_offset = tau - T;                       % relative to scan delivery
ns = p.lid.n_time_slots;
slot = min(floor(tau / (T / ns)) + 1, ns);   % which 10 ms slot (1..ns)
if numel(G) == 1
    slot(:) = 1;  ns = 1;                    % still container: one pose, one cast (faster)
end

r_all = NaN(N, 1);
on_cont = false(N, 1);                       % which samples hit the container
% Step 10 (O8) hooks, neutral by default: worker (A73), rain/fog (A69),
% container-side loss (A71), heading error (A72).
[ws, wr] = env_worker_segs(p);
k_att = 0;  side_loss = 0;  yaw_err = 0;
if isfield(p, 'env')
    k_att = p.env.atten_db / p.lid.needed_reach;  side_loss = p.env.lid_side_loss;
    yaw_err = deg2rad(p.env.lid_yaw_deg);
end
for j = 1:ns
    idx = find(slot == j);
    if isempty(idx), continue; end
    [segs, is_cont, refl] = scene_segments(G(j), bay, true, sr.paint_refl);
    if ~isempty(ws)
        segs = [segs; ws];  is_cont = [is_cont(:); false(size(ws, 1), 1)];  refl = [refl(:); wr];
    end
    % Unit normal of every segment, for the incidence angle.
    e = segs(:, 3:4) - segs(:, 1:2);
    nrm = [-e(:, 2), e(:, 1)] ./ sqrt(sum(e.^2, 2));

    d = dirs(idx, :);
    [r, id] = ray_cast(o, d, segs, p.lid.dist_limit_max);
    hit = id > 0;

    % Return signal of a diffuse surface: rho * cos(inc) / r^2 (A19). Valid if
    % at least the datasheet point (10 % square-on at 15 m). A beam running
    % along the wall meets it at a grazing angle and returns little light.
    s = zeros(numel(idx), 1);
    cos_inc = abs(sum(d(hit, :) .* nrm(id(hit), :), 2));
    s(hit) = refl(id(hit)) .* cos_inc ./ r(hit).^2;
    if k_att > 0, s(hit) = s(hit) .* 10 .^ (-k_att * r(hit) / 10); end
    ok = hit & s >= p.lid.sig_ref & r >= p.lid.range_min;
    if side_loss > 0
        % Flat container side (A71): returns from every container edge except
        % the rear face (the edge with the smallest mean x) may be lost.
        ic = find(is_cont);  [~, kr] = min(segs(ic, 1) + segs(ic, 3));  rear_id = ic(kr);
        sd = ok;  sd(ok) = is_cont(id(ok)) & id(ok) ~= rear_id;
        ok(sd) = rand(nnz(sd), 1) >= side_loss;
    end
    r(~ok) = NaN;
    r_all(idx) = r;
    oc = false(numel(idx), 1);
    oc(ok) = is_cont(id(ok));
    on_cont(idx) = oc;
end

% ---- Step 4d: error terms (all zero in a 'nominal' realisation) ----
% Validity is decided above, on the true return. The errors then change only
% the distance the sensor reports, as on the real device.
v = ~isnan(r_all);
% Fixed for the run: mounting offset and drift of the scanner core (every
% sample), surface offset of the container side (container samples only; the
% building is the reference).
r_all(v) = r_all(v) + sr.lid_mount + sr.lid_drift;
r_all(on_cont) = r_all(on_cont) + sr.lid_surface;
if sr.lid_errors_on
    % New for every sample: N(0, 2 cm) redrawn until inside the +-3 cm
    % datasheet accuracy (truncated normal, as for the rangers).
    nv = nnz(v);
    e_rand = p.lid.sigma * randn(nv, 1);
    bad = abs(e_rand) > p.lid.noise_trunc;
    while any(bad)
        e_rand(bad) = p.lid.sigma * randn(nnz(bad), 1);
        bad = abs(e_rand) > p.lid.noise_trunc;
    end
    r_all(v) = r_all(v) + e_rand;
    % Output in 10 mm steps (datasheet resolution).
    r_all(v) = p.lid.quant * round(r_all(v) / p.lid.quant);
end

sc.range = r_all';
sc.valid = ~isnan(sc.range);
if yaw_err ~= 0
    % Knocked bracket (A72): the rays went out at the true angles, but the
    % scanner reports every angle turned by the heading error.
    sc.angle = sc.angle + yaw_err;
    sc.ang_off = sc.ang_off + yaw_err;   % the monitor rebuilds angles from the grid + ang_off
    dirs = [cos(sc.angle(:)), sin(sc.angle(:))];
end
sc.xy = o + sc.range(sc.valid)' .* dirs(sc.valid, :);
end
