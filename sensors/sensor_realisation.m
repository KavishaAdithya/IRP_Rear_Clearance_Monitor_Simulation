function sr = sensor_realisation(p, mode)
% sensor_realisation  Sensor and target properties that stay FIXED during one
%   docking run but change from run to run (paint, mounting offsets, drift...).
%   Inputs: p (default_params), mode 'nominal' or 'random'. Output: struct sr.
%   Why a separate struct: the sensor models must not draw these values
%   themselves, or every 10 ms frame would see a different paint colour.
%   Drawing them once per run, here, also makes a run repeatable from its seed.
%
%   'nominal': no errors at all (step 4a physics only), paint at 12 %.
%   'random' : every term drawn from its range in Guide §3A. Uses MATLAB's
%              global random stream, so seed it first, e.g.
%                  rng(seed, 'twister');  sr = sensor_realisation(p, 'random');
%              The per-frame noise in ranger_model then continues the same
%              stream, so the whole run repeats from that one seed.
%   Step 4d adds the LiDAR terms.

if nargin < 2, mode = 'nominal'; end
n = p.rng.n;
U = @(a, m) a * (2 * rand(1, m) - 1);       % m draws, uniform on [-a, +a]

switch mode
    case 'nominal'
        sr.mode = 'nominal';
        sr.paint_refl = p.sens.paint_refl_nominal;   % container paint reflectivity (0-1)
        sr.rng_errors_on = false;                    % no per-frame noise, no 1 cm rounding
        sr.rng_mount   = zeros(1, n);                % [m]   face offset from the wall line
        sr.rng_aim     = zeros(1, n);                % [rad] beam aim error in plan
        sr.rng_drift   = zeros(1, n);                % [m]   temperature drift
        sr.rng_surface = zeros(1, n);                % [m]   paint/corrugation offset seen by Li

    case 'random'
        sr.mode = 'random';
        % Paint: uniform between the darkest paint the LiDAR can see (12 %, §6.5)
        % and the datasheet white point (90 %). ASSUMPTION A18 (uniform).
        sr.paint_refl = p.lid.min_reflectivity + rand * (0.90 - p.lid.min_reflectivity);
        sr.rng_errors_on = true;
        % Bounded geometry and drift: uniform (Guide §3A "Still to decide").
        sr.rng_mount   = U(p.rng.mount_tol, n);                 % A13
        sr.rng_aim     = U(deg2rad(p.rng.aim_tol_deg), n);      % A14
        sr.rng_drift   = U(p.rng.drift_tol, n);                 % A15
        sr.rng_surface = U(p.rng.surface_var, n);               % Table 12, A17

    otherwise
        error('sensor_realisation: unknown mode %s.', mode);
end
end
