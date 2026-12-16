function W = s5b_warn_table(out, E, p)
% One row per warning [lat caution, rear caution, lat stop, rear stop]:
% [true cross t, true cross step, hand lamp step, model lamp step,
%  latency from the TRUE crossing, Table 13 path budget,
%  latency from the MEASURED crossing (sample time of the first of the two
%  confirming scans; NaN when a ranger fired first)].
% Hand rule (from the estimates only): LiDAR = 2nd of two face scans in a row
% below the threshold + 7 steps; ranger = first frame flagged + 3 steps;
% whichever is first. Model = first step the lamp covers the warning.
lg = out.log;  dt = p.sim.dt;
thr  = [p.thr.lat_caution, p.thr.rear_caution, p.thr.lat_stop, p.thr.rear_stop];
tru  = [lg.lat_gap, lg.rear_gap, lg.lat_gap, lg.rear_gap];
est  = {E.corner_gap, E.rear_gap, E.corner_gap, E.rear_gap};
rflg = {any(E.w_rng_c, 2), [], any(E.w_rng_s, 2), []};
C = lamp_covers(E.lamp, p);
d_lid = round((p.lat.resid_lidar + p.lat.lamp) / dt);
d_rng = round((p.lat.resid_ranger + p.lat.lamp) / dt);
W = NaN(4, 7);
for j = 1:4
    kc = find(tru(:, j) < thr(j) - 1e-9, 1);      % 1 nm: ignore round-off at the dock
    if isempty(kc) || kc == 1, continue; end            % no crossing inside the run
    hand = Inf;  t_m = NaN;
    ok = find(E.lid_ok);  b = est{j}(ok) < thr(j);
    i2 = find(b(1:end-1) & b(2:end), 1);
    if ~isempty(i2)
        hand = E.scan_k(ok(i2 + 1)) + d_lid;
        t_m  = E.scan_t(ok(i2)) + E.t_meas(ok(i2));     % when the gap was sampled
    end
    if ~isempty(rflg{j})
        kr = find(rflg{j}, 1);
        if ~isempty(kr), hand = min(hand, kr + d_rng); end
    end
    km = find(C(:, j), 1);
    path = p.lat.lidar_path;
    if ~isempty(rflg{j}) && ~isempty(find(rflg{j}, 1)) && find(rflg{j}, 1) + d_rng <= hand
        path = p.lat.ranger_path;  t_m = NaN;
    end
    W(j, :) = [lg.t(kc), kc, hand, km, max(0, lg.t(km) - lg.t(kc)), path, lg.t(km) - t_m];
end
end
