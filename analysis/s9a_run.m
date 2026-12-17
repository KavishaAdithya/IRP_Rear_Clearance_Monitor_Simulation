function [out, dr] = s9a_run(p, i, faults)
% s9a_run  Step 9a: run i of the O6 set (same draws and noise, o6_draw) with
%   the given faults (fault_inject struct array with t_on set; [] = healthy).
%   Closed loop, D16 'correct' rule, realistic sensors (p must have them on).
%   The monitor has no fault layers yet (step 9b), so this shows only what
%   the faulty readings do to the lamp.
dr = o6_draw(p, i);
run = s5d_run(dr.pd, dr.psi, dr.gamma, dr.L, dr.phase, dr.y0);
run.v0 = dr.v0;  run.sr = dr.sr;  run.fault = faults;
out = simulate_run(dr.pd, run);
end
