function rd = ranger_model(g, bay, p)
% ranger_model  Benewake TF-Luna rangers L1-L4 on the wall, one frame (100 Hz).
%   Inputs: g (container_geometry), bay (bay_geometry), p. Output: struct rd with
%   range (1 x n) [m] and valid (1 x n, logical). Invalid readings are NaN.
%   Each ranger sits on the wall at (x_i, wall_y), 2.0 m high, looking along +y
%   (straight out from the wall).
%   Height: z = 2.0 m is inside the container body range 1.25-4.40 m (App. C), so
%   in plan view the beam always meets the container when one is in front of it.
%   A z-check only matters once mounting tolerance is added (step 4).

[segs, is_cont] = scene_segments(g, bay);
n = p.rng.n;
rd.range = NaN(1, n);

for i = 1:n
    o = [bay.rng_x(i), bay.rng_y(i)];
    % Step 3: single centre ray. STEP 4: replace with rays across the 2 deg beam
    % (p.rng.beam) and take the nearest return.
    [r, id] = ray_cast(o, [0, 1], segs);
    if id > 0 && is_cont(id)
        rd.range(i) = r;
    end
end

if ~p.sens.perfect
    % STEP 4: add the error models here (not in step 3):
    %   - range window p.rng.range_min..range_max (0.2-2.5 m at 10 % reflectivity)
    %   - random error N(0, p.rng.sigma = 3.0 cm), bounded by p.rng.accuracy
    %   - resolution (p.rng.resolution_err) and surface variation (p.rng.surface_var)
    %   - reflectivity / signal floor (p.rng.signal_floor, assumption A2)
    error('ranger_model: realistic sensor errors are not implemented yet (build step 4).');
end

rd.valid = ~isnan(rd.range);
end
