function M = coverage_map(p, L, x_r, yaw_deg, lat, sr, which)
% coverage_map  Run coverage_pose over a grid of still-container poses (O5).
%   Inputs: p, container length L [m], vectors x_r [m], yaw_deg [deg], lat [m],
%   sr (sensor_realisation), which ('both' | 'rng' | 'lid', default 'both').
%   Output M: one array per coverage_pose field, size [nx, nyaw, nlat]
%   (per-ranger fields [nx, nyaw, nlat, 4]), plus the grid vectors.

if nargin < 7 || isempty(which), which = 'both'; end
bay = bay_geometry(p);
nx = numel(x_r);  ny = numel(yaw_deg);  nl = numel(lat);  n = p.rng.n;
sc_f = {'reachable', 'rear_gap', 'n_rear', 'n_side', 'n_cont', 'rear_err', ...
        'corner_err', 'rear_seen', 'corner_seen', 'shortfall', 'lat_blind', 'rear_blind'};
rg_f = {'rng_truth', 'rng_rule', 'rng_valid', 'rng_err', 'rng_need', ...
        'rng_hole', 'rng_phantom', 'rng_used'};
for f = sc_f, M.(f{1}) = NaN(nx, ny, nl); end
for f = rg_f, M.(f{1}) = NaN(nx, ny, nl, n); end
for il = 1:nl
    for iy = 1:ny
        psi = deg2rad(yaw_deg(iy));
        for ix = 1:nx
            cv = coverage_pose(L, x_r(ix), psi, lat(il), p, bay, sr, which);
            for f = sc_f, M.(f{1})(ix, iy, il) = cv.(f{1}); end
            for f = rg_f, M.(f{1})(ix, iy, il, :) = cv.(f{1}); end
        end
    end
end
% Flags are stored as 0/1 doubles. An unreachable pose (rear inside the
% platform) has reachable = 0 and its other fields at their empty values.
M.L = L;  M.x_r = x_r;  M.yaw_deg = yaw_deg;  M.lat = lat;
end
