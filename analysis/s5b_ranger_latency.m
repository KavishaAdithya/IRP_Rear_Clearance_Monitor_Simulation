function L = s5b_ranger_latency(out, E, p)
% Each ranger against the true gap at its own x: steps where the truth goes
% from >= threshold to < threshold while that ranger has read for 4 frames.
% Latency = (first flag at or after the crossing + 3 steps) - crossing.
lg = out.log;  dt = p.sim.dt;
d_rng = round((p.lat.resid_ranger + p.lat.lamp) / dt);
thr = [p.thr.lat_caution, p.thr.lat_stop];  F = {E.w_rng_c, E.w_rng_s};
L = zeros(0, 3);
for i = 1:p.rng.n
    T = lg.lat_gap_rng(:, i);  V = lg.rng_valid(:, i);
    for j = 1:2
        kc = find(T(1:end-1) >= thr(j) & T(2:end) < thr(j)) + 1;
        for k = kc(:)'
            if k <= 4 || ~all(V(k-4:k)), continue; end
            kf = k - 1 + find(F{j}(k:end, i), 1);
            if isempty(kf), continue; end
            L(end+1, :) = [(kf + d_rng - k) * dt, i, j];          %#ok<AGROW>
        end
    end
end
end
