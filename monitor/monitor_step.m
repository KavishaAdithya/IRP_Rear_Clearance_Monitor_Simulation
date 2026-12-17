function [mon, st] = monitor_step(mon, t, rng_range, rng_valid, scan, p, rng_rx)
% monitor_step  One 10 ms step of the whole monitor (steps 5a-5c, 9b).
%   Used both for replay (monitor_replay) and inside the closed loop
%   (simulate_run with run.closed_loop), so both run exactly the same code.
%   Inputs: ONLY what the sensors send (Guide §4):
%     mon        monitor memory (monitor_init)
%     t          time of this step [s]
%     rng_range  1 x 4 ranger readings this frame [m];  rng_valid 1 x 4
%     scan       [] if no LiDAR scan is delivered this step, otherwise a
%                struct with range, angle (incl. the grid offset) and t_offset
%     p          parameters
%     rng_rx     1 x 4 frame arrived (optional, default all true; step 9b)
%   Output st:
%     rng_gap  1 x 4 filtered ranger gaps [m] (preprocess, N = 4)
%     est      LiDAR estimate of this scan (estimate_gaps), [] if no scan
%     wo       warning_logic output (wo.lamp = lamp state shown now)
%     flt      fault state (fault_layers; step 9b, only with p.flt.layers_on)
%   With p.flt.layers_on (step 9b) the four fault layers run around the
%   filtering: Layers 1-2 on the raw ranger frame before the N = 4 average
%   (a held-out frame does not enter it), Layers 1-4 on each scan, then the
%   excluded sensors are dropped before the warning logic and a confirmed
%   fault shows degraded (CA2 §7.5).

if nargin < 7 || isempty(rng_rx), rng_rx = true(size(rng_range)); end
on = p.flt.layers_on;
if on
    [mon.flt, rng_range, rng_valid] = fault_layers('rng', mon.flt, t, rng_range, rng_valid, rng_rx, p);
end
[mon, rf] = preprocess('rng', mon, rng_range, rng_valid, p);
st.rng_gap = rf.gap;
st.est = [];
sc_in = [];
if ~isempty(scan)
    lp = preprocess('lid', scan.range, scan.angle, scan.t_offset, p);
    st.est = estimate_gaps([], lp, p);
    use = true;
    if on
        [mon.flt, use] = fault_layers('scan', mon.flt, t, scan.range, scan.angle, st.est, rf.gap, p);
    end
    if use
        sc_in = struct('lid_ok', st.est.lid_ok, 'rear_gap', st.est.rear_gap, ...
                       'corner_gap', st.est.corner_gap);
    end
end
fi = [];
g = st.rng_gap;
if on
    mon.flt = fault_layers('step', mon.flt, t, rf.gap, ~isempty(scan), p);
    F = mon.flt;
    g(F.excl(1:p.rng.n)) = NaN;                       % excluded rangers are ignored (§7.5)
    if F.excl(end), sc_in = []; end
    fi = struct('deg', F.deg, 'lid_excl', F.excl(end));
    st.flt = F;
end
[mon, st.wo] = warning_logic(mon, t, g, sc_in, p, fi);
end
