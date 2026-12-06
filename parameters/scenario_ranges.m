function R = scenario_ranges(p)
% scenario_ranges  Monte Carlo ranges and distributions (Guide §3A, §7).
%   Input: p (default_params). Output: struct R. Each entry has fields
%   dist ('uniform'), a, b (range edges) and src (CA2 source or rule).
%   Step 4 holds the sensor part only; driver and geometry ranges are added
%   in steps 7-8. Rule (§3A): a CA2 nominal is the mean of its range, a CA2
%   limit is the edge of its range.

u = @(a, b, src) struct('dist', 'uniform', 'a', a, 'b', b, 'src', src);

% Container paint reflectivity: 12 % is the CA2 limit for the LiDAR reach,
% so it is the lower edge in normal runs; 10-12 % is an O8 stress case.
R.sens.paint_refl = u(p.lid.min_reflectivity, p.sens.reflectivity_range(2), ...
    'CA2 §4.1/§6.5: 10-90 % datasheet points; LiDAR needs >= 12 %');

% Target surface variation (container corrugation): a per-run constant offset
% per sensor, so N = 4 averaging cannot remove it.
R.sens.rng_surface = u(-p.rng.surface_var, p.rng.surface_var, 'Table 12: +/-2.5 cm');
R.sens.lid_surface = u(-p.lid.surface_var, p.lid.surface_var, 'Table 12: +/-2.5 cm');

% LiDAR scan rate (healthy: 10 Hz +/- 10 %) and timing phase (0-100 ms).
R.sens.lid_rate  = u(p.lid.rate * (1 - p.lid.rate_tol), p.lid.rate * (1 + p.lid.rate_tol), ...
    'Table 16: 10 Hz +/- 10 %');
R.sens.lid_phase = u(0, 2 * pi, 'Guide §3A.C: timing phase over one scan');

% Container body height span (decides the vertical hit check).
R.veh.deck_height      = u(p.veh.deck_height_range(1), p.veh.deck_height_range(2), 'App. C');
R.veh.container_height = u(p.veh.container_height_range(1), p.veh.container_height_range(2), 'App. C');
end
