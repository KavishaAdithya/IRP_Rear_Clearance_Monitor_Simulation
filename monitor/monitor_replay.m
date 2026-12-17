function E = monitor_replay(out, p)
% monitor_replay  Run the monitor over the sensor log of a finished run, step
%   by step with monitor_step (the same code the closed loop uses, step 5c).
%   Input: out from simulate_run with run.sensors = true. Only the sensor
%   fields of the log are read (rng_range, rng_valid, scans), never the truth.
%   Output E:
%     rng_gap   K x 4 filtered ranger gaps per step [m]
%     scan_t    S x 1 delivery time of each scan [s];  scan_k  S x 1 step index
%     rear_gap, corner_gap, psi, x_r, t_meas, lid_ok   S x 1, per scan
%     y_pred    S x 4
%   Warning logic (step 5b):
%     t       K x 1 step times [s]
%     lamp    K x 1 lamp state shown (p.lamp codes; p.lamp.OFF before start)
%     w_rng   K x 2 ranger decision [lateral caution, stop] (before delay)
%     w_rng_c, w_rng_s  K x 4 caution / stop flag of each ranger (before delay)
%     w_lid   K x 4 LiDAR confirmed flags (before delay; NaN = not known)
%     w_av    K x 2 [any ranger gap, rear face fresh] (before delay)
%     excl    K x 5 sensors excluded, unisol K x 1 (step 9b, p.flt.layers_on)

lg = out.log;  sc = out.scans;
K = numel(lg.t);  S = numel(sc.t);  n = p.rng.n;
mon = monitor_init(p);

E.rng_gap = NaN(K, n);
E.scan_t = sc.t;  E.scan_k = sc.k;
z = NaN(S, 1);
E.rear_gap = z;  E.corner_gap = z;  E.psi = z;  E.x_r = z;  E.t_meas = z;
E.lid_ok = false(S, 1);  E.y_pred = NaN(S, n);
E.t = lg.t(:);
E.lamp = NaN(K, 1);  E.w_rng = NaN(K, 2);  E.w_rng_c = false(K, n);  E.w_rng_s = false(K, n);
E.w_lid = NaN(K, 4);  E.w_av = NaN(K, 2);
E.excl = false(K, n + 1);  E.unisol = false(K, 1);     % step 9b fault state (layers on)

scan_at = zeros(K, 1);  scan_at(E.scan_k) = 1:S;      % which scan is delivered at step k
for k = 1:K
    s = scan_at(k);
    scan = [];
    if s > 0
        scan = struct('range', sc.range(s, :), 'angle', sc.angle + sc.ang_off(s), ...
                      't_offset', sc.t_offset);
    end
    rx = [];  if isfield(lg, 'rng_rx'), rx = lg.rng_rx(k, :); end
    [mon, st] = monitor_step(mon, E.t(k), lg.rng_range(k, :), lg.rng_valid(k, :), scan, p, rx);
    if isfield(st, 'flt'), E.excl(k, :) = st.flt.excl;  E.unisol(k) = st.flt.unisol; end
    E.rng_gap(k, :) = st.rng_gap;
    if s > 0
        e = st.est;
        E.lid_ok(s) = e.lid_ok;   E.rear_gap(s) = e.rear_gap;  E.corner_gap(s) = e.corner_gap;
        E.psi(s) = e.psi;         E.x_r(s) = e.x_r;            E.t_meas(s) = e.t_meas;
        E.y_pred(s, :) = e.y_pred;
    end
    wo = st.wo;
    E.lamp(k) = wo.lamp;  E.w_rng(k, :) = wo.rng;  E.w_lid(k, :) = wo.lid;  E.w_av(k, :) = wo.av;
    E.w_rng_c(k, :) = wo.rng_on(1, :);  E.w_rng_s(k, :) = wo.rng_on(2, :);
end
end
