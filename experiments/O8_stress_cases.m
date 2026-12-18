% O8_stress_cases  Step 10c (O8): operating-condition stress cases (Guide §8
%   step 10, §5 O8; D23, A68-A74). Design unchanged after O7 (user 2026-12-18).
%   Each cell switches ONE condition on at one severity and re-runs the first
%   n O6 runs (same seeds, draws and noise as 9c, layers on), so each stress
%   run is paired with the 'healthy' cell run of the same seed. Severities
%   are swept until a requirement breaks (CA2 gives no weather or site
%   values); the break point is the result. Not judged by the script.
%   Cells (o8_cells): healthy; dark paint 8/5/3 %; rain/fog 1/3/6/10 dB;
%   fouled ranger window x0.5/0.25/0.1; ranger multipath 1/5/20 % of frames;
%   LiDAR side-return loss 25/50/90 %; knocked bracket 0.25/0.5/1/2 deg;
%   worker in the lateral / rear gap (behaviour check, 20 runs, not scored);
%   overspeed 4-6 km/h (outside R1: reported); no slowing at caution.
%   Night and low supply at L4 are not simulated (D23 item 5).
%   Parts: A code checks; B batch (checkpoint, resumable); C results per cell
%   (R3 errors, R4 false faults, R5 false, R8 missed, contact, grey, latency,
%   degraded, dock outcome) and the class of each cell:
%     unchanged   no contact, no false/missed, no degraded beyond healthy, R3 ok
%     fails safe  degraded or stops short, but no contact / missed warning
%     fails UNSAFE contact or a missed warning (R8) in any run
%   D CSV and figure.
%   Options (set before the call):
%     o8_quick = true   2 runs per cell (50 runs, about 20 min in Octave)
%   Full run: 25 cells, 1,420 runs; about 1 h in MATLAB (2.6 s per run in 9c),
%   about 9 h in Octave. Checkpoint every 10 runs in results/O8_ckpt/
%   (resume by re-running; delete after a parameter or code change).
%   Output: results/O8_runs.csv, results/O8_summary.png.

clc;
if ~exist('o8_quick', 'var') || isempty(o8_quick), o8_quick = false; end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), fullfile(root, 'sensors'), ...
        fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;  p1.flt.layers_on = true;
sfx = '';  mode_str = 'FULL';  if o8_quick, sfx = '_quick';  mode_str = 'QUICK TEST'; end
res_dir = fullfile(root, 'results');  if ~exist(res_dir, 'dir'), mkdir(res_dir); end
ck_dir = fullfile(res_dir, ['O8_ckpt' sfx]);  if ~exist(ck_dir, 'dir'), mkdir(ck_dir); end
yes = @(c) double(logical(c));
rows = {};

C = o8_cells(p1, o8_quick);  nc = numel(C);
J = zeros(0, 2);
for c = 1:nc, J = [J; repmat(c, C(c).n, 1), (1:C(c).n)']; end %#ok<AGROW>
nJ = size(J, 1);
fprintf('O8 stress cases: %s mode, %d cells, %d runs\n', mode_str, nc, nJ);

%% A. Code checks
rows(end+1, :) = {'A  jobs unique (cell, run)', nJ, size(unique(J, 'rows'), 1), 0};
rows(end+1, :) = {'A  run indices inside the O6 600', 1, yes(all(J(:, 2) >= 1 & J(:, 2) <= p.o6.n)), 0};
rows(end+1, :) = {'A  healthy cell first (pairing reference)', 1, yes(strcmp(C(1).cond, 'none')), 0};
pr0 = p1;  pr0 = rmfield(pr0, 'env');
[r0, o0] = o6_one_run(pr0, 1);  [rh, oh] = o8_one_run(p1, C(1), 1);
rows(end+1, :) = {'A  healthy cell run 1 = O6 run 1 without hooks (lamp)', 1, yes(isequal(o0.log.lamp, oh.log.lamp)), 0};
rows(end+1, :) = {'A  ... same seed as O6 / 9c run 1', r0.seed, rh.seed, 0};

%% B. Batch
tic;
R = run_batch(@(k) o8_one_run(p1, C(J(k, 1)), J(k, 2)), nJ, ...
              struct('file', fullfile(ck_dir, 'o8_runs.mat'), 'label', 'O8'));
tB = toc;
rows(end+1, :) = {'B  all runs done', nJ, numel(R), 0};
okj = numel(R) == nJ && isequal([R.i]', J(:, 2)) && isequal({R.cell}', {C(J(:, 1)).name}');
rows(end+1, :) = {'B  same jobs as planned (checkpoint matches)', 1, yes(okj), 0};
rows(end+1, :) = {'B  no run hit the time guard (A7)', 0, sum(strcmp({R.reason}, 'timeout')), 0};

fprintf('\nStep 10c O8 stress cases   (%s)   %s mode\n', p.version, mode_str);
fprintf('%-56s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 96));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};  pass = abs(dv) <= rows{i, 4};  n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-56s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 96));

%% C. Results per cell (reported, not judged)
cellk = J(:, 1)';
R3 = 0.15;  hm = cellk == 1;
h_deg = [R(hm).degraded];  h_fin = [R(hm).final_rear];
fprintf('\nC  Results per cell (n runs each, paired seeds; R3 limit 15 cm; latency = measured, D18, limit 500 ms)\n');
fprintf('   %-24s %3s %5s %5s %5s %5s %6s %6s %6s %6s %6s %7s %7s %7s %-13s\n', 'cell', 'n', 'cont', 'false', 'miss', 'grey', ...
        'deg', 'fltF', 'short', 'R3rear', 'R3cor', 'R3rng', 'lat_ms', 'minLat', 'class');
cls = cell(1, nc);  n_uns = zeros(1, nc);  n_safe = zeros(1, nc);
for c = 1:nc
    m = cellk == c;  Rm = R(m);  n = numel(Rm);
    cont = sum([Rm.contact]);  fa = sum([Rm.false] > 0);  mi = sum([Rm.missed] > 0);  gr = sum([Rm.grey]);
    dg = sum([Rm.degraded]);
    ff = sum([Rm.n_excl] > 0 | [Rm.unisol] > 0 | [Rm.su_deg] > 0);       % fault flagged (no sensor fault injected)
    short = sum([Rm.final_rear] > 0.50 + 1e-9);       % stopped short: above the CA2 §6.2 band (0.20-0.50 m)
    er = max([Rm.err_rear]);  ec = max([Rm.err_corner]);  eg = max([Rm.err_rng]);
    lat = max([[Rm.lm_lat_caution], [Rm.lm_rear_caution], [Rm.lm_lat_stop], [Rm.lm_rear_stop]]);
    ml = min([Rm.min_lat]);
    pair = J(m, 2)';
    extra_deg = sum([Rm.degraded] & ~h_deg(pair));
    unsafe = cont + sum(([Rm.missed] > 0)) ;
    n_uns(c) = sum([Rm.contact] > 0 | [Rm.missed] > 0);
    n_safe(c) = sum(~([Rm.contact] > 0 | [Rm.missed] > 0) & ([Rm.degraded] & ~h_deg(pair) | ...
                    [Rm.final_rear] > h_fin(pair) + 0.10));
    if unsafe > 0
        cls{c} = 'fails UNSAFE';
    elseif extra_deg > 0 || n_safe(c) > 0 || fa > 0
        cls{c} = 'fails safe';
    elseif max([er, eg]) > R3
        cls{c} = 'R3 exceeded';
    else
        cls{c} = 'unchanged';
    end
    if strcmp(C(c).cond, 'worker'), cls{c} = [cls{c} ' (behaviour)']; end
    if strcmp(C(c).cond, 'speed'),  cls{c} = [cls{c} ' (outside R1)']; end
    fprintf('   %-24s %3d %5d %5d %5d %5d %6d %6d %6d %6.1f %6.1f %6.1f %7.0f %7.3f %-13s\n', C(c).name, n, cont, fa, mi, gr, ...
            dg, ff, short, 100 * er, 100 * ec, 100 * eg, 1000 * lat, ml, cls{c});
end
fprintf('   cont = runs with contact; false / miss = runs with a false / missed warning (grey-zone rule, D18);\n');
fprintf('   grey = grey-zone episodes; deg = runs that showed degraded; fltF = runs with a sensor flagged faulty\n');
fprintf('   (no fault injected: the condition, not a sensor, caused it); short = final rear gap above the CA2 band;\n');
fprintf('   R3 = largest error in motion (cm): LiDAR rear, LiDAR corner, filtered ranger; lat_ms = largest measured\n');
fprintf('   latency of any warning; minLat = smallest true lateral gap (m). Class: unchanged / fails safe (degraded or\n');
fprintf('   stops short, no contact or missed) / fails UNSAFE (contact or missed). Worker cells: the truth does not\n');
fprintf('   include the person, so false/missed are not meaningful there (A73, D23); overspeed is outside R1 (A74).\n');
for c = 2:nc
    m = cellk == c;  pair = J(m, 2)';
    d_fin = [R(m).final_rear] - h_fin(pair);
    if any(abs(d_fin) > 0.10)
        fprintf('   %-24s final rear gap moved > 10 cm in %d runs (paired with healthy)\n', C(c).name, sum(abs(d_fin) > 0.10));
    end
end
fprintf('   Batch time %.0f s.\n', tB);

%% D. CSV and figure
f_csv = fullfile(res_dir, ['O8_runs' sfx '.csv']);
write_rows_csv(R, f_csv);
fprintf('Saved %s\n', f_csv);
fig = figure('Visible', 'off', 'Position', [100 100 1200 450]);
nn = arrayfun(@(c) sum(cellk == c), 1:nc);
bar([100 * n_uns ./ nn; 100 * n_safe ./ nn]', 'stacked');
set(gca, 'XTick', 1:nc, 'XTickLabel', {C.name});
if exist('OCTAVE_VERSION', 'builtin') == 0, xtickangle(45); end
ylim([0 105]);  grid on;  box on;  ylabel('% of runs');
legend({'unsafe (contact or missed)', 'safe failure (degraded or stopped short)'}, 'Location', 'northwest');
title('O8 stress cases: runs that changed against their healthy pair');
f_fig = fullfile(res_dir, ['O8_summary' sfx '.png']);
print(fig, f_fig, '-dpng', '-r150');  close(fig);
fprintf('Saved %s\n', f_fig);
if n_fail == 0
    fprintf('All %d code checks PASSED (results above are reported, not judged by the script).\n', size(rows, 1));
else
    fprintf('%d of %d code checks FAILED.\n', n_fail, size(rows, 1));
end
clear o8_quick
