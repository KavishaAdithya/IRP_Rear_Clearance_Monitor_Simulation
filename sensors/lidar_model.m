function [sc, dbg] = lidar_model(g, bay, p, sr, ang)
% lidar_model  Slamtec RPLIDAR S3 on the platform post: the samples at the given
%   beam angles, all taken against one container pose.
%   Inputs: g (container_geometry), bay (bay_geometry), p, optional sr
%   (draw_sensor_realisation; needed when p.sens.perfect is false), optional
%   ang (1 x K beam angles [rad, from +x, anticlockwise]; default: one full
%   instant scan of p.lid.points_per_scan beams).
%   Output sc (what the monitor may see): angle, range (1 cm steps, NaN = no
%   return), valid, amp (normalised return signal, >= 1 valid), xy (valid
%   points in the bay frame, K x 2, from the nominal post position).
%   Output dbg (verification only): r_true (true range of each valid point),
%   is_cont (point lies on the container), e_noise, e_surf, e_quant.
%   Raw points only: the wall mask, median filter and clustering belong to the
%   monitor (monitor/preprocess.m, step 5). The rotating-scan timing is done by
%   lidar_scanner.m, which calls this function for the beams swept each step.

if nargin < 5 || isempty(ang)
    N = p.lid.points_per_scan;
    ang = (0:N-1) * (2 * pi / N);
end
ang = ang(:)';
K = numel(ang);
dirs = [cos(ang(:)), sin(ang(:))];
o = [bay.lid_x, bay.lid_y];
sc.angle = ang;

if p.sens.perfect
    % Step 3: container + wall, no reach limit, no noise.
    [segs, is_cont] = scene_segments(g, bay);
    [r, id] = ray_cast(o, dirs, segs);
    sc.range = r';
    sc.valid = ~isnan(sc.range);
    sc.amp = NaN(1, K);
    sc.xy = o + reshape(sc.range(sc.valid), [], 1) .* dirs(sc.valid, :);
    if nargout > 1
        dbg.r_true = sc.range;
        dbg.is_cont = false(1, K);
        dbg.is_cont(id > 0) = is_cont(id(id > 0));
    end
    return;
end

% ---- Step 4: realistic RPLIDAR S3 ----
[segs, is_cont, meta] = scene_segments(g, bay, sr);
[r, id] = ray_cast(o, dirs, segs);
hit = id > 0;

% Height check: the horizontal scan plane at z = 2.0 m must meet the surface
% (it passes over the 1.22 m platform face; always meets the container body).
zok = false(K, 1);
zok(hit) = p.lid.z >= meta.zlo(id(hit)) & p.lid.z <= meta.zhi(id(hit));

% Return signal and reach (floor = 10 % target at 15 m).
amp = NaN(K, 1);
cos_inc = abs(sum(dirs(zok, :) .* meta.normal(id(zok), :), 2));
amp(zok) = return_amp(meta.refl(id(zok)), cos_inc, r(zok), p.lid.signal_floor, p.env.k_env);
valid = zok & amp >= 1;

on_cont = false(K, 1);
on_cont(hit) = is_cont(id(hit));

% Table 12 terms per point: datasheet accuracy (random, bounded), container
% surface variation (per-run constant, container points only), environment
% hook (O8), then 1 cm output resolution.
nv = nnz(valid);
e_noise = zeros(K, 1);  e_surf = zeros(K, 1);  e_env = zeros(K, 1);
if sr.noise && nv > 0
    e_noise(valid) = trunc_randn(nv, p.lid.sigma, p.lid.accuracy)';
end
e_surf(valid & on_cont) = sr.lid_surf;
if p.env.sigma_lid > 0 && nv > 0
    e_env(valid) = p.env.sigma_lid * randn(nv, 1);
end
m = r + e_noise + e_surf + e_env;
meas = NaN(K, 1);
meas(valid) = round(m(valid) / p.lid.res_step) * p.lid.res_step;

sc.range = meas';
sc.valid = valid';
sc.amp = amp';
sc.xy = o + reshape(meas(valid), [], 1) .* dirs(valid, :);   % column even when K = 1

if nargout > 1
    rt = NaN(1, K);  rt(valid) = r(valid);
    dbg.r_true = rt;
    dbg.is_cont = (valid & on_cont)';
    dbg.e_noise = e_noise';
    dbg.e_surf = e_surf';
    eq = NaN(1, K);  eq(valid) = meas(valid) - m(valid);
    dbg.e_quant = eq;
end
end
