function sc = lidar_model(G, bay, p, sr)
% lidar_model  Slamtec RPLIDAR S3 on the platform post, one 360 deg scan (10 Hz).
%   Inputs:
%     G   container_geometry. Perfect sensors (step 3): one geometry, a snapshot.
%         Realistic (step 4c): either one geometry (a still container) or a
%         1 x n_time_slots array, G(j) = container pose at the middle of the
%         j-th 10 ms slot of the 100 ms rotation (built by simulate_run).
%     bay bay_geometry;  p default_params;  sr sensor_realisation (realistic only).
%   Output sc (what the sensor sends: distance and angle per sample, no signal
%   strength, datasheet Fig. 1-4):
%     angle    1 x N [rad, anticlockwise from +x]
%     range    1 x N [m], NaN = no usable return (sensor sends distance 0)
%     valid    1 x N logical
%     xy       K x 2 valid points in the bay frame
%     t_offset 1 x N [s] time of each sample relative to the end of the scan
%              (-0.1 ... 0). Known from the angle, so the monitor may use it.
%   Raw points only: the wall mask, median filter and clustering belong to the
%   monitor (monitor/preprocess.m, step 5).

N = p.lid.points_per_scan;
sc.angle = (0:N-1) * (2 * pi / N);           % exact 0.1125 deg grid (A23)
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
if numel(G) == 1, G = repmat(G, 1, ns); end  % still container: same pose in every slot

r_all = NaN(N, 1);
for j = 1:ns
    idx = find(slot == j);
    if isempty(idx), continue; end
    [segs, ~, refl] = scene_segments(G(j), bay, true, sr.paint_refl);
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
    ok = hit & s >= p.lid.sig_ref & r >= p.lid.range_min;
    r(~ok) = NaN;
    r_all(idx) = r;
end
% STEP 4d adds here: random error, surface variation, 10 mm output step,
% mounting and drift (same distributions as the rangers).

sc.range = r_all';
sc.valid = ~isnan(sc.range);
sc.xy = o + sc.range(sc.valid)' .* dirs(sc.valid, :);
end
