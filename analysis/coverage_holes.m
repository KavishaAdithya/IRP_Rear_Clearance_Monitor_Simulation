function H = coverage_holes(p, L, yaw_deg, lat, sr)
% coverage_holes  Fine scan of each container end passing each ranger (O5).
%   Where the rear (or front) end of the container passes a wall ranger, the
%   beam can meet the end face. With yaw psi that face is slanted only psi off
%   the beam line, so the return is weak (cos(incidence) = sin|psi|) and the
%   distance grows fast: about 1/tan|psi| metres per metre of travel. Readings
%   there can drop out ("holes"). This scans x_r in 1 cm steps across each end.
%   Inputs: p, L [m], yaw_deg, lat (vectors), sr (sensor_realisation).
%   Output H: one row per (yaw, lat, ranger, end) that has any reachable pose:
%     [L, yaw_deg, lat, ranger, end (1 rear, 2 front), width_model, width_hand,
%      x_from, x_to]   widths [m]; x_from/x_to = model hole extent in x_r (NaN if none)
%
%   Hand width. Hole = needed (true gap <= 1.7 m) but invalid. Only the slanted
%   end face can give it: the rear face when psi > 0, the front face when
%   psi < 0. Moving Delta into the slant, the beam meets the face at
%       d = lat + Delta / tan|psi|,   Delta from 0 to W sin|psi|,
%   with signal rho sin|psi| / d^2, valid while d <= d* = sqrt(rho sin|psi| / sig_ref).
%   So the hole is d in (max(lat, d*), min(lat + W cos psi, 1.7)], i.e.
%       Delta in tan|psi| * (max(lat, d*) - lat,  min(lat + W cos psi, 1.7) - lat].
%   For psi = 0 there is no slanted face and the width is 0.

bay = bay_geometry(p);
W = p.veh.container_width;
step = p.cov.fine_step;
off = -p.cov.fine_half:step:p.cov.fine_half;
H = zeros(0, 9);
for iy = 1:numel(yaw_deg)
    psi = deg2rad(yaw_deg(iy));
    s = abs(sin(psi));
    x_reach = max(0, W * sin(psi));          % rear gap > 0  <=>  x_r > x_reach
    for il = 1:numel(lat)
        for i = 1:p.rng.n
            xi = p.rng.x(i);
            for ev = 1:2
                if ev == 1, xc = xi; else, xc = xi - L * cos(psi); end
                xr = xc + off;
                ok = xr > x_reach;
                if ~any(ok), continue; end
                hole = false(size(xr));
                for k = find(ok)
                    cv = coverage_pose(L, xr(k), psi, lat(il), p, bay, sr, 'rng');
                    hole(k) = cv.rng_hole(i);
                end
                w_mod = step * nnz(hole);
                if any(hole)
                    xf = min(xr(hole));  xt = max(xr(hole));
                else
                    xf = NaN;  xt = NaN;
                end
                % Hand interval of x_r (empty unless the slanted face is this end).
                w_hand = 0;
                slant = (ev == 1 && psi > 0) || (ev == 2 && psi < 0);
                if slant
                    dstar = sqrt(sr.paint_refl * s / p.rng.sig_ref);
                    d_lo = max(lat(il), dstar);
                    d_hi = min(lat(il) + W * cos(psi), p.rng.needed_reach);
                    if d_hi > d_lo
                        D = tan(abs(psi)) * ([d_lo, d_hi] - lat(il));   % Delta range
                        if ev == 1, a = xc + D(1);  b = xc + D(2);       % rear: x_r = x_i + Delta
                        else,       a = xc - D(2);  b = xc - D(1);       % front: x_r = xc - Delta
                        end
                        a = max(a, x_reach);                             % reachable part only
                        w_hand = max(0, b - a);
                    end
                end
                H(end+1, :) = [L, yaw_deg(iy), lat(il), i, ev, w_mod, w_hand, xf, xt]; %#ok<AGROW>
            end
        end
    end
end
end
