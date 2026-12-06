function cov = coverage_map(p, opts)
% coverage_map  Which sensors can measure the container, over a grid of poses.
%   Inputs: p (with p.sens.perfect = false), optional opts with fields
%     xs    rear-corner x grid [m]          (default 0.25:0.25:16; x = 0 is contact)
%     gaps  near rear-corner lateral gap [m] (default 0.15:0.05:2.6)
%     Ls    container lengths                (default both)
%     psis  yaw angles [rad]                 (default 0 and yaw_max)
%     refl_rng, refl_lid  paint reflectivity for each sensor (default 10 %
%           for the rangers, the CA2 worst datasheet point; 12 % for the
%           LiDAR, its CA2 limit)
%   Output: struct cov with xs, gaps, and per case c (L x psi) the maps
%     n_rng{c}   number of rangers with a valid reading (clamped counts)
%     clamp{c}   true where at least one valid reading is clamped at 0.2 m
%     beside{c}  number of rangers beside the container (geometry only)
%     lid_pts{c} number of valid LiDAR points on the container
%     lid_ok{c}  lid_pts >= p.proc.lid_cluster_min
%     miss_rng{c} poses where a ranger is beside the container with a true
%                 gap <= needed reach (1.7 m) but gives no valid reading
%   Sensors are noise-free here (reach and geometry only).

if nargin < 2, opts = struct(); end
def = struct('xs', 0.25:0.25:p.veh.farthest_corner_x, 'gaps', 0.15:0.05:2.6, ...
             'Ls', p.veh.container_lengths, 'psis', [0, p.veh.yaw_max], ...
             'refl_rng', p.sens.reflectivity_range(1), 'refl_lid', p.lid.min_reflectivity);
fn = fieldnames(def);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}), opts.(fn{i}) = def.(fn{i}); end
end
assert(~p.sens.perfect, 'coverage_map needs the realistic sensor models (p.sens.perfect = false).');

bay = bay_geometry(p);
sr_r = draw_sensor_realisation(p, [], 'nominal');  sr_r.paint_refl = opts.refl_rng;
sr_l = draw_sensor_realisation(p, [], 'nominal');  sr_l.paint_refl = opts.refl_lid;

nx = numel(opts.xs);  ng = numel(opts.gaps);
cov.xs = opts.xs;  cov.gaps = opts.gaps;  cov.cases = {};
c = 0;
for L = opts.Ls
    for psi = opts.psis
        c = c + 1;
        cov.cases{c} = sprintf('%.0f ft, psi = %.0f deg', L / 0.3048, rad2deg(psi));
        n_rng = zeros(ng, nx);  clamp = false(ng, nx);  beside = zeros(ng, nx);
        lid_pts = zeros(ng, nx);  miss = false(ng, nx);
        for ix = 1:nx
            for ig = 1:ng
                s = struct('x', opts.xs(ix), 'y', opts.gaps(ig), 'psi', psi, 'gamma', 0);
                g = container_geometry(s, L, p);
                rd = ranger_model(g, bay, p, sr_r);
                n_rng(ig, ix) = nnz(rd.valid);
                clamp(ig, ix) = any(rd.status == 2);
                bes = ~isnan(g.lat_gap_rng);
                beside(ig, ix) = nnz(bes);
                need = bes & g.lat_gap_rng <= p.rng.needed_reach;
                miss(ig, ix) = any(need & ~rd.valid);
                [~, d] = lidar_model(g, bay, p, sr_l);
                lid_pts(ig, ix) = nnz(d.is_cont);
            end
        end
        cov.n_rng{c} = n_rng;  cov.clamp{c} = clamp;  cov.beside{c} = beside;
        cov.lid_pts{c} = lid_pts;  cov.lid_ok{c} = lid_pts >= p.proc.lid_cluster_min;
        cov.miss_rng{c} = miss;
    end
end
cov.opts = opts;
end
