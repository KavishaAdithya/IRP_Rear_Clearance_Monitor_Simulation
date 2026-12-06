function [rd, dbg] = ranger_model(g, bay, p, sr)
% ranger_model  Benewake TF-Luna rangers L1-L4 on the wall, one frame (100 Hz).
%   Inputs: g (container_geometry), bay (bay_geometry), p, optional sr
%   (draw_sensor_realisation; needed when p.sens.perfect is false).
%   Output rd (what the monitor may see):
%     range  1 x n [m], 1 cm steps, NaN if invalid
%     valid  1 x n logical
%     amp    1 x n normalised return signal (>= 1 is above the floor; NaN if none)
%     status 1 x n: 0 ok, 1 no target, 2 clamped at range_min (VALID),
%                   3 weak signal, 4 target missed in height (z)
%   Output dbg (verification only, never passed to the monitor):
%     r_true 1 x n true range along the beam ray that gave the reading,
%     e_noise, e_surf, e_quant, e_env 1 x n error terms [m].
%   Each ranger sits on the wall at (x_i, wall_y), 2.0 m high, looking along +y.
%   TF-Luna frames are at the engine step (100 Hz); lateral motion inside one
%   frame is <= f * v * dt = 1.4 mm, so no sub-step timing is modelled.

ST_OK = 0;  ST_NONE = 1;  ST_CLAMP = 2;  ST_WEAK = 3;  ST_Z = 4;
n = p.rng.n;
rd.range  = NaN(1, n);
rd.amp    = NaN(1, n);
rd.status = ST_NONE * ones(1, n);
z0 = zeros(1, n);
dbg = struct('r_true', NaN(1, n), 'e_noise', z0, 'e_surf', z0, 'e_quant', z0, 'e_env', z0);

if p.sens.perfect
    % Step 3: single centre ray, container only, no limits or noise.
    [segs, is_cont] = scene_segments(g, bay);
    for i = 1:n
        o = [bay.rng_x(i), bay.rng_y(i)];
        [r, id] = ray_cast(o, [0, 1], segs);
        if id > 0 && is_cont(id)
            rd.range(i) = r;
            rd.status(i) = ST_OK;
        end
    end
    rd.valid = ~isnan(rd.range);
    dbg.r_true = rd.range;
    return;
end

% ---- Step 4: realistic TF-Luna ----
[segs, ~, meta] = scene_segments(g, bay, sr);
K = p.rng.n_beam_rays;
a = linspace(-p.rng.beam / 2, p.rng.beam / 2, K)';     % ray angles across the 2 deg beam
if K == 1, a = 0; end                                   % centre ray only (tests)
dirs = [sin(a), cos(a)];                                % boresight +y (out from the wall)
z_s = p.rng.z;

for i = 1:n
    o = [bay.rng_x(i), bay.rng_y(i)];
    [r, id] = ray_cast(o, dirs, segs);
    hit = id > 0;
    if ~any(hit), continue; end                         % status: no target

    % Height check: the beam must meet the surface it hits in plan view.
    zok = false(K, 1);
    zok(hit) = z_s >= meta.zlo(id(hit)) & z_s <= meta.zhi(id(hit));
    if ~any(zok)
        rd.status(i) = ST_Z;
        continue;
    end

    % Return signal of each ray that hits in height.
    amp = NaN(K, 1);
    cos_inc = abs(sum(dirs(zok, :) .* meta.normal(id(zok), :), 2));
    amp(zok) = return_amp(meta.refl(id(zok)), cos_inc, r(zok), p.rng.signal_floor, p.env.k_env);
    strong = zok & amp >= 1;
    if ~any(strong)
        rd.status(i) = ST_WEAK;
        rd.amp(i) = max(amp(zok));
        continue;
    end

    % Nearest strong return inside the beam (conservative).
    rs = r;  rs(~strong) = Inf;
    [r0, j] = min(rs);
    rd.amp(i) = amp(j);
    dbg.r_true(i) = r0;

    if r0 < p.rng.range_min && p.rng.clamp_min
        % Below the minimum range: the sensor reports its floor (decision D3).
        rd.range(i) = p.rng.range_min;
        rd.status(i) = ST_CLAMP;
        dbg.e_quant(i) = p.rng.range_min - r0;
        continue;
    elseif r0 < p.rng.range_min
        rd.status(i) = ST_NONE;
        continue;
    end

    % Table 12 terms: datasheet accuracy (random, bounded), surface variation
    % (per-run constant), environment hook (O8), then 1 cm output resolution.
    if sr.noise
        dbg.e_noise(i) = trunc_randn(1, p.rng.sigma, p.rng.accuracy);
    end
    dbg.e_surf(i) = sr.rng_surf(i);
    if p.env.sigma_rng > 0
        dbg.e_env(i) = p.env.sigma_rng * randn;
    end
    m = r0 + dbg.e_noise(i) + dbg.e_surf(i) + dbg.e_env(i);
    rd.range(i) = round(m / p.rng.res_step) * p.rng.res_step;
    dbg.e_quant(i) = rd.range(i) - m;
    rd.status(i) = ST_OK;
end

rd.valid = rd.status == ST_OK | rd.status == ST_CLAMP;
rd.range(~rd.valid) = NaN;
end
