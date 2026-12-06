function sc = lidar_model(g, bay, p)
% lidar_model  Slamtec RPLIDAR S3 on the platform post, one 360 deg scan (10 Hz).
%   Inputs: g (container_geometry), bay (bay_geometry), p. Output: struct sc with
%   angle (1 x N) [rad, from +x, anticlockwise], range (1 x N) [m, NaN = no
%   return], valid (1 x N) and xy (valid points in the bay frame, K x 2).
%   Raw points only: the wall mask, median filter and clustering belong to the
%   monitor (monitor/preprocess.m, step 5).

N = p.lid.points_per_scan;
sc.angle = (0:N-1) * (2 * pi / N);
dirs = [cos(sc.angle(:)), sin(sc.angle(:))];
o = [bay.lid_x, bay.lid_y];

segs = scene_segments(g, bay);
r = ray_cast(o, dirs, segs);          % step 3: no reach limit
sc.range = r';

if ~p.sens.lid_perfect
    % STEP 4c/4d: add the error models here (not in step 3):
    %   - reach: p.lid.range_at_10pct = 15 m, 16.3 m needs paint >= 12 % (p.lid.min_reflectivity)
    %   - random error N(0, p.lid.sigma = 2.0 cm), bounded by p.lid.accuracy
    %   - resolution and surface variation (Table 12)
    %   - scan-rate jitter (p.lid.rate_tol) and timing phase
    error('lidar_model: realistic sensor errors are not implemented yet (build steps 4c-4d).');
end

sc.valid = ~isnan(sc.range);
sc.xy = o + sc.range(sc.valid)' .* dirs(sc.valid, :);
end
