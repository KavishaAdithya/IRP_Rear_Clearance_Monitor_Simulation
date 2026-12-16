function [mon, st] = monitor_step(mon, t, rng_range, rng_valid, scan, p)
% monitor_step  One 10 ms step of the whole monitor (steps 5a-5c).
%   Used both for replay (monitor_replay) and inside the closed loop
%   (simulate_run with run.closed_loop), so both run exactly the same code.
%   Inputs: ONLY what the sensors send (Guide §4):
%     mon        monitor memory (monitor_init)
%     t          time of this step [s]
%     rng_range  1 x 4 ranger readings this frame [m];  rng_valid 1 x 4
%     scan       [] if no LiDAR scan is delivered this step, otherwise a
%                struct with range, angle (incl. the grid offset) and t_offset
%     p          parameters
%   Output st:
%     rng_gap  1 x 4 filtered ranger gaps [m] (preprocess, N = 4)
%     est      LiDAR estimate of this scan (estimate_gaps), [] if no scan
%     wo       warning_logic output (wo.lamp = lamp state shown now)

[mon, rf] = preprocess('rng', mon, rng_range, rng_valid, p);
st.rng_gap = rf.gap;
st.est = [];
sc_in = [];
if ~isempty(scan)
    lp = preprocess('lid', scan.range, scan.angle, scan.t_offset, p);
    st.est = estimate_gaps([], lp, p);
    sc_in = struct('lid_ok', st.est.lid_ok, 'rear_gap', st.est.rear_gap, ...
                   'corner_gap', st.est.corner_gap);
end
[mon, st.wo] = warning_logic(mon, t, st.rng_gap, sc_in, p);
end
