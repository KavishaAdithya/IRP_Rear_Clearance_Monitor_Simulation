function [lo, hi] = start_y0_range(p, run)
% start_y0_range  Allowed start lateral gap y0 (near rear corner, x = run.x0)
%   for drawn starts (step 5d, D16, A38). Inputs: p, run (x0, psi, gamma).
%   Outputs: lo, hi [m].
%   lo: the lateral stop line (p.thr.lat_stop). A start below it begins
%       inside the stop zone (tested on its own, S5d part F).
%   hi: the start that, with no lateral stop, drifts in to exactly the
%       overhang limit at the end: the far rear corner at the platform far
%       edge + p.dock.overhang_max. A start above it never reaches the stop
%       line and docks off-target (S5d part E). The drift is taken to the top
%       of the CA2 §6.2 final-stop band (p.run.y0_x_end = 0.50 m): the least
%       drift, so hi is on the safe side.
%   Hand: hi = 2.74 + 0.20 - 2.438 cos(psi) + f (x0 - 0.50); about
%   0.502 + 15.5 f at small yaw. Valid for psi >= 0 (rear near corner nearest).
f = sin(run.psi) + (p.veh.L3 / p.veh.L2) * sin(run.gamma);
assert(run.psi >= 0, 'start_y0_range: written for psi >= 0.');
y_end_max = p.site.platform_y_range(2) + p.dock.overhang_max - p.veh.container_width * cos(run.psi);
lo = p.thr.lat_stop;
hi = y_end_max + f * (run.x0 - p.run.y0_x_end);
end
