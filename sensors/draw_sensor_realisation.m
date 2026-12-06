function sr = draw_sensor_realisation(p, R, mode)
% draw_sensor_realisation  Per-run sensor quantities, drawn once per run.
%   Inputs: p, R (scenario_ranges; may be [] for 'nominal'), mode 'random' or
%   'nominal'. Output: struct sr with
%     noise       true = add the per-frame random error (Table 12 accuracy)
%     paint_refl  container paint reflectivity
%     rng_surf    1 x n surface offset per ranger [m]
%     lid_surf    LiDAR surface offset on the container [m]
%     lid_rate, lid_period, lid_theta0   scan rate [Hz], period [s], rotor phase [rad]
%     cont_zlo, cont_zhi                 container body z-span [m]
%   'nominal' has no randomness: no noise, zero offsets, 90 % paint, 10 Hz,
%   phase 0, mid-range body. Callers may overwrite fields for forced tests.

if nargin < 3, mode = 'random'; end
switch mode
    case 'nominal'
        sr.noise      = false;
        sr.paint_refl = p.sens.reflectivity_range(2);
        sr.rng_surf   = zeros(1, p.rng.n);
        sr.lid_surf   = 0;
        sr.lid_rate   = p.lid.rate;
        sr.lid_theta0 = 0;
        deck = mean(p.veh.deck_height_range);
        h    = mean(p.veh.container_height_range);
    case 'random'
        if isempty(R), R = scenario_ranges(p); end
        sr.noise      = true;
        sr.paint_refl = draw(R.sens.paint_refl, 1);
        sr.rng_surf   = draw(R.sens.rng_surface, p.rng.n);
        sr.lid_surf   = draw(R.sens.lid_surface, 1);
        sr.lid_rate   = draw(R.sens.lid_rate, 1);
        sr.lid_theta0 = draw(R.sens.lid_phase, 1);
        deck = draw(R.veh.deck_height, 1);
        h    = draw(R.veh.container_height, 1);
    otherwise
        error('draw_sensor_realisation: unknown mode %s', mode);
end
sr.lid_period = 1 / sr.lid_rate;
sr.cont_zlo = deck;
sr.cont_zhi = deck + h;
sr.mode = mode;
end


function v = draw(e, n)
% One draw of n values from a scenario_ranges entry.
switch e.dist
    case 'uniform', v = e.a + (e.b - e.a) * rand(1, n);
    otherwise, error('draw_sensor_realisation: unknown distribution %s', e.dist);
end
end
