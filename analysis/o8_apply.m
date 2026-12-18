function dr = o8_apply(p, dr, c, i)
% o8_apply  Step 10 (O8): switch one stress condition on for O6 run i.
%   Inputs: p, dr = o6_draw(p, i) (the paired healthy draws), c = one cell of
%   o8_cells, i = run index. Output: dr with dr.pd.env / dr.sr / dr.v0 changed.
%   No random number is drawn here, so the run's noise stream is the healthy
%   one (paired with 9c); the hooks draw only while they are on.
switch c.cond
    case 'none'
    case 'paint',    dr.sr.paint_refl = c.val;                                % A68
    case 'atten',    dr.pd.env.atten_db = c.val;                              % A69
    case 'foul'                                                               % A70: L1-L4 in turn
        f = ones(1, p.rng.n);  f(mod(i - 1, p.rng.n) + 1) = c.val;  dr.pd.env.rng_foul = f;
    case 'rng_mp',   dr.pd.env.rng_mp_prob = c.val;                           % A71
    case 'lid_side', dr.pd.env.lid_side_loss = c.val;                         % A71
    case 'yaw',      dr.pd.env.lid_yaw_deg = c.val;                           % A72
    case 'worker',   dr.pd.env.worker = p.o8.worker(c.val, :);                % A73
    case 'speed'                                                              % A74 (a): evenly spaced, no draw
        s = p.o8.speed_kmh;  dr.v0 = (s(1) + (s(2) - s(1)) * (i - 0.5) / p.o8.n_runs) / 3.6;
    case 'nocaution', dr.pd.env.ignore_caution = true;                        % A74 (b)
    otherwise, error('o8_apply: unknown condition %s', c.cond);
end
end
