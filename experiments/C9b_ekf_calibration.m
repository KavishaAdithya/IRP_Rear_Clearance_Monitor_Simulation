% C9b_ekf_calibration  Step 9b: calibrate the Layer 4 limit (D22, A63) and
%   record how close every healthy reading comes to each fault-layer limit.
%   Healthy runs only, drawn like O6 (o6_draw) but from their OWN seed block
%   (seed_base + 9000 + i, never the 600 O6 / 9c seeds), fault layers on,
%   with the Layer 4 limit switched off (Inf) so the test cannot change the
%   runs it is calibrated on. For each run: largest Layer 4 statistic q per
%   ranger, reference-target deviation, Layer 2 jumps, Layer 3 residual,
%   and any exclusion by Layers 1-3 (a false fault, reported).
%   Rule fixed BEFORE running (D22, A63): limit = 1.5 x the largest healthy q
%   over all runs and rangers, rounded up to a whole number.
%   Default 60 runs (about 22 min in Octave, about 2 min in MATLAB).
%   Options set before the call: c9b_runs = 1:60 (a part, to split the work
%   over several sessions; the summary then covers only that part).
%   Output: printed table, results/C9b_ekf_calibration.csv. Code checks only.

clc;
if ~exist('c9b_runs', 'var') || isempty(c9b_runs), c9b_runs = 1:60; end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;
p1.flt.layers_on = true;  p1.flt.ekf_nis_max = Inf;            % Layer 4 measured, never acting
pc = p1;  pc.o6.seed_offset = p.flt.calib_seed_offset;         % own seed block (D22)
n = numel(c9b_runs);
Q = zeros(n, 4);  R = zeros(n, 9);  rows = {};
fprintf('C9b Layer 4 calibration: %d healthy runs, seeds %d + i\n', n, p.runs.seed_base + pc.o6.seed_offset);
t0 = tic;
for j = 1:n
    i = c9b_runs(j);
    dr = o6_draw(pc, i);
    run = s5d_run(dr.pd, dr.psi, dr.gamma, dr.L, dr.phase, dr.y0);
    run.v0 = dr.v0;  run.sr = dr.sr;
    out = simulate_run(dr.pd, run);
    F = out.flt;
    Q(j, :) = F.q4max;
    R(j, :) = [i, F.ref_dev, max(F.j2max(1:4)), F.j2max(5), max(F.e3max), sum(F.excl), F.unisol, ...
               any(out.log.lamp == p.lamp.DEGRADED), strcmp(out.reason, 'stopped')];
    if mod(j, 10) == 0, fprintf('   %d / %d runs, %.0f s\n', j, n, toc(t0)); end
end
qmax = max(Q(:));
lim = ceil(1.5 * qmax);
fprintf('\nLargest healthy value per run (max over runs; median in brackets)\n');
fprintf('   Layer 4 q, L1-L4:          %s   (median %s)\n', sprintf('%6.2f ', max(Q, [], 1)), sprintf('%5.2f ', median(Q, 1)));
fprintf('   Layer 1 reference |dx|:    %.3f m (limit %.2f m)\n', max(R(:, 2)), p.flt.ref_tol);
fprintf('   Layer 2 ranger jump:       %.3f m (limit %.2f m, after %d frames)\n', max(R(:, 3)), p.flt.rng_jump_max, p.flt.rng_grace);
fprintf('   Layer 2 LiDAR rear jump:   %.3f m (limit %.2f m)\n', max(R(:, 4)), p.flt.lid_jump_max);
fprintf('   Layer 3 residual:          %.3f m (limit %.2f m)\n', max(R(:, 5)), p.flt.cross_max);
fprintf('   False faults (Layers 1-3): %d runs with an exclusion, %d unisolated, %d with degraded shown\n', ...
        sum(R(:, 6) > 0), sum(R(:, 7)), sum(R(:, 8)));
fprintf('\nLayer 4 limit by the fixed rule (A63): 1.5 x %.2f, rounded up = %d\n', qmax, lim);
fprintf('Batch time %.0f s (%.1f s per run)\n', toc(t0), toc(t0) / n);
hdr = {'i', 'ref_dev', 'rng_jump', 'lid_jump', 'e3max', 'n_excl', 'unisol', 'degraded', 'stopped', 'q_L1', 'q_L2', 'q_L3', 'q_L4'};
res_dir = fullfile(root, 'results');  if ~exist(res_dir, 'dir'), mkdir(res_dir); end
fcsv = fullfile(res_dir, 'C9b_ekf_calibration.csv');
fid = fopen(fcsv, 'w');  fprintf(fid, '%s\n', strjoin(hdr, ','));
fprintf(fid, [repmat('%.6g,', 1, numel(hdr) - 1) '%.6g\n'], [R, Q]');  fclose(fid);
fprintf('Saved %s\n', fcsv);
ok = all(R(:, 9) == 1) && all(isfinite(Q(:)));
if ~ok, error('C9b: a run did not end stopped or a statistic is missing.'); end
fprintf('Code checks PASSED (all runs ended stopped, statistics complete).\n');
