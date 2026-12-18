function C = o8_cells(p, quick)
% o8_cells  Step 10 (O8): the stress cells, one condition and severity each
%   (D23, A68-A74). Output: struct array with fields
%     name   short label;  cond  condition key (see o8_apply);  val  severity;
%     n      runs (O6 runs 1..n, seeds paired with 9c).
%   quick = true: p.o8.quick_n runs per cell.
if nargin < 2, quick = false; end
o = p.o8;  C = struct('name', {}, 'cond', {}, 'val', {}, 'n', {});
add = @(C, name, cond, val, n) [C, struct('name', name, 'cond', cond, 'val', val, 'n', n)];
N = o.n_runs;  NW = o.n_worker;
if quick, N = o.quick_n;  NW = o.quick_n; end
C = add(C, 'healthy', 'none', 0, N);
for v = o.paint,    C = add(C, sprintf('paint %.0f %%', 100 * v), 'paint', v, N); end
for v = o.atten_db, C = add(C, sprintf('rain/fog %.0f dB', v), 'atten', v, N); end
for v = o.foul,     C = add(C, sprintf('fouled x%.2f', v), 'foul', v, N); end
for v = o.rng_mp,   C = add(C, sprintf('ranger multipath %.0f %%', 100 * v), 'rng_mp', v, N); end
for v = o.lid_side, C = add(C, sprintf('LiDAR side loss %.0f %%', 100 * v), 'lid_side', v, N); end
for v = o.yaw_deg,  C = add(C, sprintf('bracket %.2f deg', v), 'yaw', v, N); end
C = add(C, 'worker lateral gap', 'worker', 1, NW);
C = add(C, 'worker rear gap', 'worker', 2, NW);
C = add(C, 'overspeed 4-6 km/h', 'speed', 0, N);
C = add(C, 'no slowing at caution', 'nocaution', 0, N);
end
