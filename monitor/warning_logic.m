function [mon, wo] = warning_logic(mon, t, rng_gap, scan, p, fi)
% warning_logic  One 10 ms step of the warning logic (step 5b).
%   Inputs:
%     mon      monitor memory (monitor_init); this function uses mon.warn
%     t        time of this step [s]
%     rng_gap  1 x 4 filtered ranger gaps from preprocess [m], NaN = unavailable
%     scan     [] if no LiDAR scan was delivered this step, otherwise a struct
%              with fields lid_ok, rear_gap, corner_gap (from estimate_gaps)
%     p        parameters
%     fi       (optional, step 9b) fault input: fi.deg = a confirmed fault
%              (fault_layers), fi.lid_excl = LiDAR excluded. [] = none.
%   Outputs: mon (updated) and wo:
%     lamp     lamp state shown now (p.lamp codes, p.lamp.OFF before start)
%     rng      1 x 2 ranger decision now [any lateral caution, any stop]
%     rng_on   2 x 4 per-ranger flags now [caution; stop]
%     lid      1 x 4 LiDAR confirmed flags now (NaN = not known)
%     av       1 x 2 availability now [any ranger gap, rear face fresh]
%   Sees only sensor-derived estimates, never the true gaps (Guide §4).
%
%   Rules (CA2 source):
%   - Thresholds 1.5 / 0.5 m lateral, 4.0 / 1.0 m rear (R1, R2). A warning
%     switches on below its threshold and off only above threshold + 5 cm (§6.9).
%   - Rangers decide every frame on the N = 4 average (that is their filter).
%   - LiDAR flags change only after 2 scans in a row agree (§6.9), on and off
%     (D10). A scan without the rear face neither counts nor breaks the run.
%     A flag not yet known (after wake, or after the face was lost) takes its
%     value from the first scan that sees the face; later changes need the 2
%     scans (step 9.0, D20, A33). Otherwise a gap read right on a line can keep
%     a flag unknown, and the lamp dark, for many scans (O6 run 139: 0.75 s).
%   - The smaller valid gap wins: any lateral source can raise a lateral warning (§5.3).
%   - Rear gap missing: no rear face for 0.2 s (Table 16). Lateral gap missing:
%     no ranger gap and no LiDAR corner. Either -> degraded (R4), never clear.
%   - Delays (A32): ranger flags 30 ms, LiDAR flags 70 ms, "missing" 20 ms.
%   - Lamp OFF until both gaps are first known (A33); priority D10 as
%     changed by D17 and D24 (p.lamp.priority).
%   - Faults (step 9b, CA2 §7.5): a confirmed fault shows degraded after the
%     20 ms lamp delay (Table 14), also before the lamp has started; an
%     excluded LiDAR clears its flags at once (rear gap unknown). Start-up
%     rule (D21, A58, with p.flt.layers_on): a ranger gap available for
%     0.3 s while the lamp has not started -> degraded (latched, D22).
%   - Switch-off hold (step 9.0, D20, A49): a warning that has shown stays
%     on until its trigger has been absent for p.proc.warn_off_hold (1 s).
%     Switching on is not delayed. Stops lamp chatter when a gap sits inside
%     the 5 cm band for a long time (D16: a straightened truck creeps along
%     at a constant gap just above the 0.5 m line).

w = mon.warn;
if nargin < 6, fi = []; end
fdeg = false;
if ~isempty(fi)
    fdeg = fi.deg;
    if fi.lid_excl, w.lid_conf(:) = NaN;  w.lid_pend(:) = NaN;  w.lid_cnt(:) = 0;  w.t_last_face = -Inf; end
end

% ---- 1. Ranger decisions (every frame), with hysteresis ----
on_thr  = [p.thr.lat_caution;     p.thr.lat_stop];
off_thr = [p.thr.lat_caution_off; p.thr.lat_stop_off];
for i = 1:numel(rng_gap)
    g = rng_gap(i);
    if isnan(g)
        w.rng_on(:, i) = false;               % no reading = no opinion from this ranger
    else
        for j = 1:2
            if w.rng_on(j, i)
                w.rng_on(j, i) = ~(g > off_thr(j));    % stays on until above the off value
            else
                w.rng_on(j, i) = g < on_thr(j);
            end
        end
    end
end
rng_now = [any(w.rng_on(1, :)), any(w.rng_on(2, :))];

% ---- 2. LiDAR decisions (only when a scan is delivered), 2-scan confirmation ----
if ~isempty(scan) && scan.lid_ok
    w.t_last_face = t;
    g   = [scan.rear_gap, scan.rear_gap, scan.corner_gap, scan.corner_gap];
    on  = [p.thr.rear_caution, p.thr.rear_stop, p.thr.lat_caution, p.thr.lat_stop];
    off = [p.thr.rear_caution_off, p.thr.rear_stop_off, p.thr.lat_caution_off, p.thr.lat_stop_off];
    for i = 1:4
        if w.lid_conf(i) == 1
            r = ~(g(i) > off(i));              % keep on unless above the off value
        else
            r = g(i) < on(i);                  % off or not known yet
        end
        if isnan(w.lid_conf(i))
            w.lid_conf(i) = r;  w.lid_pend(i) = NaN;  w.lid_cnt(i) = 0;   % first face scan sets it (A33)
        elseif r == w.lid_conf(i)
            w.lid_pend(i) = NaN;  w.lid_cnt(i) = 0;        % agrees: nothing pending
        else
            if w.lid_pend(i) == r
                w.lid_cnt(i) = w.lid_cnt(i) + 1;
            else
                w.lid_pend(i) = r;  w.lid_cnt(i) = 1;
            end
            if w.lid_cnt(i) >= p.proc.lid_confirm_scans
                w.lid_conf(i) = r;  w.lid_pend(i) = NaN;  w.lid_cnt(i) = 0;
            end
        end
    end
end
face_fresh = (t - w.t_last_face) < p.flt.lid_timeout - 1e-9;
if ~face_fresh
    w.lid_conf(:) = NaN;  w.lid_pend(:) = NaN;  w.lid_cnt(:) = 0;   % must re-confirm
end
av_now = [any(~isnan(rng_gap)), face_fresh];
if p.flt.layers_on                             % start-up rule (A58)
    if av_now(1)
        if isnan(w.t_rng_on), w.t_rng_on = t; end
    else
        w.t_rng_on = NaN;
    end
    if ~w.started && ~isnan(w.t_rng_on) && t - w.t_rng_on >= p.flt.startup_time - 1e-9
        w.su_deg = true;
    end
end

% ---- 3. Delay lines: what reaches the lamp now was decided d steps ago ----
[w.q_rng, R] = shift(w.q_rng, double(rng_now));
[w.q_lid, L] = shift(w.q_lid, w.lid_conf);
[w.q_av,  A] = shift(w.q_av,  double(av_now));
[w.q_deg, Dg] = shift(w.q_deg, double(fdeg || w.su_deg));

% ---- 4. Lamp state ----
if ~w.started && all(~isnan(L)), w.started = true; end
if ~w.started
    lamp = p.lamp.OFF;
    if Dg == 1, lamp = p.lamp.DEGRADED; end      % a fault shows even before the start (R4)
else
    rear_ok = A(2) == 1 && ~isnan(L(1));
    lat_ok  = A(1) == 1 || (A(2) == 1 && ~isnan(L(3)));
    trig = [L(2) == 1, ...                     % rear stop
            R(2) == 1 || L(4) == 1, ...        % lateral stop
            L(1) == 1, ...                     % rear caution
            R(1) == 1 || L(3) == 1];           % lateral caution
    w.t_trig(trig) = t;                        % last step each warning was triggered
    held = (t - w.t_trig) < p.proc.warn_off_hold - 1e-9;   % switch-off hold (A49)
    act = [held(1), held(2), ~rear_ok || ~lat_ok || Dg == 1, held(3), held(4), ...
           true];                              % clear (only reached if nothing above)
    LP = p.lamp;
    on = [LP.REAR_STOP, LP.LAT_STOP, LP.DEGRADED, LP.REAR_CAUTION, LP.LAT_CAUTION, LP.CLEAR];
    on = on(act);                              % states active now
    lamp = LP.priority(find(ismember(LP.priority, on), 1));   % highest by D10/D17 order
end

mon.warn = w;
wo.lamp = lamp;  wo.rng = rng_now;  wo.rng_on = w.rng_on;  wo.lid = w.lid_conf;  wo.av = av_now;
end

function [q, out] = shift(q, in)
% FIFO delay line: return the oldest row, append the newest.
out = q(1, :);
q = [q(2:end, :); in];
end
