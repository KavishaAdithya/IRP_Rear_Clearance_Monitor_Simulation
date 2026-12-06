function rd = ranger_model(g, bay, p, sr)
% ranger_model  Benewake TF-Luna rangers L1-L4 on the wall, one frame (100 Hz).
%   Inputs: g (container_geometry), bay (bay_geometry), p, sr (sensor_realisation;
%   optional when p.sens.rng_perfect is true).
%   Output rd = what the sensor sends to the controller, nothing more:
%     range  1 x n [m], NaN when invalid
%     valid  1 x n logical
%     amp    1 x n signal strength in datasheet units (Amp >= 100 is reliable)
%     status 1 x n: 0 ok, 1 no target, 2 clamped at 0.2 m (still valid),
%                   3 weak signal (Amp < 100)
%   Each ranger sits on the wall at (x_i, wall_y), 2.0 m high, looking along +y.
%   Height: z = 2.0 m is always inside the container body (1.25-4.40 m, App. C),
%   so no height check is needed until mounting tilt is added (step 4b).

ST_OK = 0;  ST_NONE = 1;  ST_CLAMP = 2;  ST_WEAK = 3;
n = p.rng.n;
rd.range  = NaN(1, n);
rd.amp    = NaN(1, n);
rd.status = ST_NONE * ones(1, n);
[segs, is_cont] = scene_segments(g, bay);

if p.sens.rng_perfect
    % ---- Step 3: one centre ray, no limits, no noise ----
    for i = 1:n
        o = [bay.rng_x(i), bay.rng_y(i)];
        [r, id] = ray_cast(o, [0, 1], segs);
        if id > 0 && is_cont(id)
            rd.range(i) = r;
            rd.status(i) = ST_OK;
        end
    end
    rd.valid = ~isnan(rd.range);
    return;
end

% ---- Step 4a: beam width, return signal, range window (no noise yet) ----
% The 2 deg beam is a cone, so the spot has a size (3.5 cm at 1 m, manual
% Table 4). We trace K rays evenly across it. Each ray stands for 1/K of the
% light in the spot.
K = p.rng.n_beam_rays;
if K == 1
    a = 0;
else
    a = linspace(-p.rng.beam / 2, p.rng.beam / 2, K)';
end
dirs = [sin(a), cos(a)];                 % angle measured from +y (straight out)

% Unit normal of every segment, for the incidence angle.
e = segs(:, 3:4) - segs(:, 1:2);
nrm = [-e(:, 2), e(:, 1)] ./ sqrt(sum(e.^2, 2));

for i = 1:n
    o = [bay.rng_x(i), bay.rng_y(i)];
    [r, id] = ray_cast(o, dirs, segs);
    hit = id > 0;
    hit(hit) = is_cont(id(hit));         % only the container returns light here
    if ~any(hit), continue; end          % status stays "no target"

    % Signal of each ray: diffuse (Lambertian) paint returns rho*cos(inc)/r^2.
    s = zeros(K, 1);
    cos_inc = abs(sum(dirs(hit, :) .* nrm(id(hit), :), 2));
    s(hit) = sr.paint_refl * cos_inc ./ r(hit).^2;

    % Spot signal = mean over ALL rays: rays that miss add zero. So a spot that
    % only half covers the container gives about half the signal. This is how
    % the manual's rule "the target must fully cover the spot" (§3.4) enters.
    A = p.rng.amp_floor * mean(s) / p.rng.sig_ref;
    rd.amp(i) = A;
    if A < p.rng.amp_floor
        rd.status(i) = ST_WEAK;          % sensor outputs a dummy distance: invalid
        continue;
    end

    % Distance: when the spot meets surfaces at different ranges the sensor
    % gives a value between them (manual §3.4, Figure 2). Signal-weighted mean.
    r0 = sum(s(hit) .* r(hit)) / sum(s(hit));

    if r0 < p.rng.range_min && p.rng.clamp_min
        rd.range(i) = p.rng.range_min;   % decision D3: reads 0.2 m, stays valid
        rd.status(i) = ST_CLAMP;
    elseif r0 < p.rng.range_min
        rd.status(i) = ST_WEAK;          % dead zone without clamping: unreliable
    else
        rd.range(i) = r0;
        rd.status(i) = ST_OK;
    end
    % STEP 4b adds here: random error, surface variation, 1 cm resolution,
    % mounting offset and drift.
end

rd.valid = rd.status == ST_OK | rd.status == ST_CLAMP;
end
