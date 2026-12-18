function [out, H, row] = o7_probe(p, set, group, j, forced)
% o7_probe  Step 9e: look inside one O7 fault run (a probe, not a result).
%   o7_probe(p, set, group, j)          re-runs the O7 row (set, group, j)
%                                       exactly as O7_fault_injection does and
%                                       prints a timeline from the onset.
%   o7_probe(p, set, group, j, forced)  same run (seed), but the fault is forced:
%       forced.type   fault type (p.flt.fault_types)
%       forced.sensor sensor 1-5 (or [] = as drawn)
%       forced.before onset this many seconds before the end of the healthy run
%       forced.wake   true = fault present from switch-on (onset 0)
%       forced.at_rear (instead of before) onset when the healthy run's true
%                     rear gap first falls to this value (m)
%   Used to explain a single run. p must have layers on and realistic sensors.
%   Note: MATLAB and Octave draw different random numbers from the same seed,
%   so an exact row (no 'forced') only reproduces on the machine that made it.
if nargin < 5, forced = []; end
if isempty(forced)
    [row, out, H] = o7_one_run(p, set, group, j);
else
    [s_run, s_flt] = o7_seed(p, set, group, j);
    rng(s_flt, 'twister');
    faults = fault_draw(p, forced.type, forced.sensor);
    pr = p;  pr.o6.seed_offset = s_run - p.runs.seed_base - 1;
    dr = o6_draw(pr, 1);
    H = do_run(dr, [], p);
    if isfield(forced, 'wake') && forced.wake
        t_on = 0;
    elseif isfield(forced, 'at_rear')
        t_on = H.log.t(find(H.log.rear_gap <= forced.at_rear, 1));
    else
        t_on = round((H.log.t(end) - forced.before) / p.sim.dt) * p.sim.dt;
    end
    for k = 1:numel(faults), faults(k).t_on = t_on; end
    dr = o6_draw(pr, 1);
    out = do_run(dr, faults, p);
    row = struct('t_on', t_on);
end
L = out.log;  t = L.t;  LP = p.lamp;  M = out.mon;
t_on = row.t_on;
fprintf('probe: onset %.2f s, run ends %.2f s (%s), healthy ends %.2f s\n', t_on, t(end), out.reason, H.log.t(end));
fprintf('  %6s %8s %8s %8s %-16s %-8s %s\n', 't', 'true_rear', 'mon_rear', 'true_lat', 'lamp', 'excluded', 'ranger valid');
ks = unique([find(t >= t_on - 0.25, 1):round(0.25 / p.sim.dt):numel(t), numel(t)]);
for k = ks
    mr = NaN;  m = find(M.scan_k <= k, 1, 'last');
    if ~isempty(m) && M.lid_ok(m), mr = M.rear_gap(m); end
    ex = find(L.excl(k, :));  ex_s = sprintf('%d', ex);  if isempty(ex), ex_s = '-'; end
    fprintf('  %6.2f %8.3f %8.3f %8.3f %-16s %-8s %s\n', t(k), L.rear_gap(k), mr, L.lat_gap(k), ...
            lamp_name(L.lamp(k), LP), ex_s, sprintf('%d', L.rng_valid(k, :)));
end
F = out.flt;
fprintf('  fault state: excluded %s, unisolated %d, layer %s\n', mat2str(F.excl(:)'), F.unisol, mat2str(F.layer(:)'));
end


function o = do_run(dr, faults, p)
% Same as o7_one_run: one closed-loop O6-style docking with the A66 hold.
run = s5d_run(dr.pd, dr.psi, dr.gamma, dr.L, dr.phase, dr.y0);
run.v0 = dr.v0;  run.sr = dr.sr;  run.fault = faults;  run.t_hold = p.o7.t_hold;
o = simulate_run(dr.pd, run);
end
