function E = monitor_replay(out, p)
% monitor_replay  Run the monitor over the sensor log of a finished run
%   (step 5a, open loop: nothing feeds back to the driver yet).
%   Input: out from simulate_run with run.sensors = true. Only the sensor
%   fields of the log are read (rng_range, rng_valid, scans), never the truth.
%   Output E:
%     rng_gap   K x 4 filtered ranger gaps per step [m]
%     scan_t    S x 1 delivery time of each scan [s];  scan_k  S x 1 step index
%     rear_gap, corner_gap, psi, x_r, t_meas, lid_ok   S x 1, per scan
%     y_pred    S x 4

lg = out.log;  sc = out.scans;
K = numel(lg.t);  S = numel(sc.t);  n = p.rng.n;
mon = monitor_init(p);
E.rng_gap = NaN(K, n);
for k = 1:K
    [mon, rf] = preprocess('rng', mon, lg.rng_range(k, :), lg.rng_valid(k, :), p);
    E.rng_gap(k, :) = rf.gap;
end

E.scan_t = sc.t;  E.scan_k = sc.k;
z = NaN(S, 1);
E.rear_gap = z;  E.corner_gap = z;  E.psi = z;  E.x_r = z;  E.t_meas = z;
E.lid_ok = false(S, 1);  E.y_pred = NaN(S, n);
for s = 1:S
    lp = preprocess('lid', sc.range(s, :), sc.angle + sc.ang_off(s), sc.t_offset, p);
    e = estimate_gaps([], lp, p);
    E.lid_ok(s) = e.lid_ok;   E.rear_gap(s) = e.rear_gap;  E.corner_gap(s) = e.corner_gap;
    E.psi(s) = e.psi;         E.x_r(s) = e.x_r;            E.t_meas(s) = e.t_meas;
    E.y_pred(s, :) = e.y_pred;
end
end
