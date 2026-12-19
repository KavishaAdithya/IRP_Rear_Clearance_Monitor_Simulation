% O7_fault_injection  Step 9d (O7, R4): the fault runs, separate from the
%   Monte Carlo (D21). Fault layers on (step 9b). Three sets:
%     1  main: the 8 CA2 §7.6 types x 60 runs, one fault per run, sensor and
%        size drawn (A50-A56), onset uniform while the faulty sensor sees
%        the container (D21, A66)
%     2  bias-size sweep: 10 / 15 / 20 / 30 cm x 60 runs (A64)
%     3  present at wake: 8 types x 20 runs, onset 0 (A65; reported only)
%   Each run is an O6-style docking from its own seed (o7_seed), run first
%   healthy (to place the onset) and then with the fault (o7_one_run).
%   Scoring (A67; targets CA2 §7.6 / Guide §6, judged with the rule of
%   three): detection >= 95 % (0 missed in 60), isolation >= 90 %, degraded
%   within 300 ms (R4), never clear while degraded, no contact.
%   Results are REPORTED; only code checks can fail.
%   Parts: A code checks (job list, seeds, reproducible draws, fault run =
%   healthy run before onset); B the batch; C results; D CSV and figure.
%   Options (set before the call):
%     o7_quick = true   2 runs per type, 1 per bias size, 1 per wake type
%                       (28 runs, about 20 min in Octave)
%     o7_sets  = [1 2]  run only these sets (split the work)
%   Full run: 880 runs, each run twice (healthy + fault): about 11 h in
%   Octave, roughly 1-1.5 h in MATLAB. Checkpoint every 10 runs in
%   results/O7_ckpt/ (resume by re-running; delete after a parameter change).
%   Output: printed tables, results/O7_runs.csv, results/O7_summary.png.

clc;
if ~exist('o7_quick', 'var') || isempty(o7_quick), o7_quick = false; end
if ~exist('o7_sets', 'var') || isempty(o7_sets), o7_sets = 1:3; end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;  p1.flt.layers_on = true;
LP = p.lamp;  types = p.flt.fault_types;  nt = numel(types);  nbs = numel(p.o7.bias_sizes);
sfx = '';  mode_str = 'FULL';  if o7_quick, sfx = '_quick';  mode_str = 'QUICK TEST'; end
res_dir = fullfile(root, 'results');  if ~exist(res_dir, 'dir'), mkdir(res_dir); end
ck_dir = fullfile(res_dir, ['O7_ckpt' sfx]);  if ~exist(ck_dir, 'dir'), mkdir(ck_dir); end
rows = {};
yes = @(c) double(logical(c));
J = o7_jobs(p, o7_quick);
J = J(ismember(J(:, 1), o7_sets), :);
nJ = size(J, 1);
fprintf('O7 fault injection: %s mode, sets %s, %d runs\n', mode_str, mat2str(o7_sets), nJ);

%% A. Code checks
Sd = zeros(nJ, 1);
for k = 1:nJ, Sd(k) = o7_seed(p, J(k, 1), J(k, 2), J(k, 3)); end
o6s = p.runs.seed_base + p.o6.seed_offset + (1:p.o6.n);
cls = p.runs.seed_base + p.flt.calib_seed_offset + (1:1000);
rows(end+1, :) = {'A  seeds unique', nJ, numel(unique(Sd)), 0};
rows(end+1, :) = {'A  no seed shared with O6 / 9c or the calibration', 0, sum(ismember(Sd, [o6s, cls])), 0};
[~, sf1] = o7_seed(p, 1, 1, 1);
rng(sf1, 'twister');  fa = fault_draw(p, 'bias');  rng(sf1, 'twister');  fb = fault_draw(p, 'bias');
rows(end+1, :) = {'A  fault draw repeats from its seed', 1, yes(isequaln(fa, fb)), 0};
[rA, oA, hA] = o7_one_run(p1, 1, 1, 1);
kA = round(rA.t_on / p.sim.dt);                     % last step before onset
rows(end+1, :) = {'A  fault run = healthy run before onset (lamp, pose)', 1, ...
                  yes(isequal(oA.log.lamp(1:kA), hA.log.lamp(1:kA)) && isequal(oA.log.x(1:kA), hA.log.x(1:kA))), 0};
okA = rA.onset_unseen == 0;
if rA.sensors <= p.rng.n, okA = okA && hA.log.rng_valid(kA + 1, rA.sensors); end
rows(end+1, :) = {'A  onset inside the seen window (healthy run)', 1, yes(okA), 0};

%% B. The batch
tic;
R = run_batch(@(k) o7_one_run(p1, J(k, 1), J(k, 2), J(k, 3)), nJ, ...
              struct('file', fullfile(ck_dir, 'o7_runs.mat'), 'label', 'O7'));
tB = toc;
rows(end+1, :) = {'B  all runs done', nJ, numel(R), 0};
rows(end+1, :) = {'B  same jobs as planned', 1, yes(isequal([R.seed]', Sd)), 0};
rows(end+1, :) = {'B  no run hit the time guard (A7)', 0, sum(strcmp({R.reason}, 'timeout')), 0};

%% Print checks
fprintf('\nStep 9d O7 fault injection   (%s)   %s mode\n', p.version, mode_str);
fprintf('%-56s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 96));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};
    pass = abs(dv) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-56s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 96));

%% C. Results (reported, A67)
set_ = [R.set];  grp = [R.group];
lim = p.lat.fault_max;
fprintf('\nC1  Main set: 8 types, onset while the faulty sensor sees the container (D21)\n');
fprintf('   %-13s %4s %9s %9s %6s %6s %9s %7s %13s %5s %5s %6s %6s\n', 'type', 'n', 'detected', 'isolated', 'unisol', 'wrong', 'deg<=0.3s', 'masked', 't_ind med/max', 'clear', 'cont', 'missed', 'unseen');
for g = 1:nt
    m = set_ == 1 & grp == g;  if ~any(m), continue; end
    print_group(R(m), types{g}, lim);
end
print_targets(R(set_ == 1), p);

fprintf('\nC2  Bias-size sweep (A64): one bias on a drawn sensor, onset while it sees the container\n');
fprintf('   %-13s %4s %9s %9s %6s %6s %9s %7s %13s %5s %5s %6s %6s\n', 'size', 'n', 'detected', 'isolated', 'unisol', 'wrong', 'deg<=0.3s', 'masked', 't_ind med/max', 'clear', 'cont', 'missed', 'unseen');
for g = 1:nbs
    m = set_ == 2 & grp == g;  if ~any(m), continue; end
    print_group(R(m), sprintf('%.0f cm', 100 * p.o7.bias_sizes(g)), lim);
end
for g = 1:nbs
    m = set_ == 2 & grp == g;  if ~any(m), continue; end
    Rg = R(m);  rr = rule_of_three(numel(Rg), sum(~[Rg.detected]), 1 - p.flt.detect_target);
    rg = [Rg.sensors] <= 4;
    fprintf('   %5.0f cm: detection %d/%d (rangers %d/%d, LiDAR %d/%d); >= 95 %% %s (missed %d, bound on miss rate %.1f %%)\n', ...
            100 * p.o7.bias_sizes(g), sum([Rg.detected]), numel(Rg), sum([Rg(rg).detected]), sum(rg), ...
            sum([Rg(~rg).detected]), sum(~rg), ifelse_str(rr.pass, 'SHOWN', 'NOT shown'), rr.f, 100 * rr.upper95);
end

fprintf('\nC3  Present at wake (A65; reported, not judged). Times from when the sensor first sees the container\n');
fprintf('   %-13s %4s %9s %9s %6s %6s %9s %7s %13s %5s %5s %6s %6s\n', 'type', 'n', 'detected', 'isolated', 'unisol', 'wrong', 'deg<=0.3s', 'masked', 't_ind med/max', 'clear', 'cont', 'missed', 'unseen');
for g = 1:nt
    m = set_ == 3 & grp == g;  if ~any(m), continue; end
    print_group(R(m), types{g}, lim);
end
fprintf('\n   detected = sensor excluded or disagreement not isolated; isolated = exactly the faulty sensors excluded;\n');
fprintf('   deg<=0.3s = degraded shown within 300 ms of the reference (R4); masked = rear stop already on (D17; 0 under D24);\n');
fprintf('   clear = green after degraded (R4: never); cont = contact; missed = missed warnings (score_run).\n');
fprintf('   False faults before onset: %d runs.  Batch time %.0f s.\n', sum([R.pre_false] > 0), tB);

%% D. CSV and figure
f_csv = fullfile(res_dir, ['O7_runs' sfx '.csv']);
write_rows_csv(R, f_csv);
fprintf('Saved %s\n', f_csv);
fig = figure('Visible', 'off', 'Position', [100 100 1100 420]);
subplot(1, 2, 1);
dm = NaN(1, nt);  im = NaN(1, nt);
for g = 1:nt
    m = set_ == 1 & grp == g;
    if any(m), dm(g) = 100 * mean([R(m).detected]);  im(g) = 100 * mean([R(m).isolated]); end
end
bar([dm; im]');  hold on;  plot([0.5 nt + 0.5], [95 95], 'r--', [0.5 nt + 0.5], [90 90], 'm--');  hold off;
set(gca, 'XTick', 1:nt, 'XTickLabel', strrep(types, '_', ' '));  ylim([0 105]);  grid on;  box on;
ylabel('% of runs');  legend({'detected', 'isolated', '95 %', '90 %'}, 'Location', 'southwest');
title('main set: detection and isolation per type');
subplot(1, 2, 2);
db = NaN(1, nbs);
for g = 1:nbs
    m = set_ == 2 & grp == g;  if any(m), db(g) = 100 * mean([R(m).detected]); end
end
bar(100 * p.o7.bias_sizes, db);  hold on;  plot([5 35], [95 95], 'r--');  hold off;
xlim([5 35]);  ylim([0 105]);  grid on;  box on;
xlabel('bias size (cm)');  ylabel('% detected');  title('bias-size sweep');
f_fig = fullfile(res_dir, ['O7_summary' sfx '.png']);
print(fig, f_fig, '-dpng', '-r150');  close(fig);
fprintf('Saved %s\n', f_fig);

clear o7_quick o7_sets
if n_fail > 0
    error('Step 9d O7: %d code check(s) FAILED.', n_fail);
end
fprintf('All %d code checks PASSED (results above are reported, not judged by the script).\n', size(rows, 1));
