% S9e_fault_scoring  Step 9e (O7): final fault scoring from the MATLAB O7 runs.
%   No simulation: reads the two CSVs the O7 batch wrote in MATLAB and scores
%   them against the CA2 §7.6 / Guide §6 targets (R4):
%     detection >= 95 % (bias >= 10 cm), isolation >= 90 %, degraded shown
%     within 300 ms, never "clear" while degraded, no contact.
%   Each target is judged by the rule of three (CA2 §6.10): SHOWN only with
%   zero failures in the runs; otherwise the exact 95 % bound is given.
%   Two readings are printed where CA2 is not explicit (to settle with the
%   supervisor; the scoring rule itself was fixed before the runs, A67):
%     isolation: of all runs, and of the detected runs (print_targets uses
%                the second);
%     300 ms:    from the fault reference time (A67, the rule used), and from
%                the moment a layer confirmed the fault (detection to lamp).
%   Findings from the 9e probes (Octave surrogates, user decision 2026-12-18:
%   reported, design NOT changed) are printed as numbered limitations.
%   Inputs (save the MATLAB outputs under these names first):
%     results/O7_runs.csv         preferred: a full O7 run (all 880 rows, sets
%                                 1-3 in one call); otherwise the split files:
%     results/O7_runs_set1.csv    set 1, 8 types x 60     (o7_sets = 1)
%     results/O7_runs_sets23.csv  sets 2 and 3            (o7_sets = [2 3])
%     results/O7_runs_set3.csv    optional: set 3 re-run after the 9e scorer
%                                 fix (o7_sets = 3); replaces the set 3 rows.
%                                 Before the fix, a wake run whose degraded
%                                 never showed was logged as shown at 0 s
%                                 (max(0, NaN) = 0), so set 3 indication
%                                 counts from the old file are not usable.
%   Outputs: printed checks and tables, results/S9e_summary.csv,
%            results/S9e_fault_scoring.png. Run time: a few seconds.

clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'analysis'));
p = default_params();
res_dir = fullfile(root, 'results');
types = p.flt.fault_types;  nt = numel(types);  bs = p.o7.bias_sizes;  nbs = numel(bs);
lim = p.lat.fault_max;  tgt_d = 1 - p.flt.detect_target;  tgt_i = 1 - p.flt.isolate_target;
yes = @(c) double(logical(c));
rows = {};

% Source 1 (preferred): a full O7 run, results/O7_runs.csv with all 880 rows
% (sets 1-3 in one call, as run_pending does). Source 2: the committed split
% files (set 1, sets 2+3, and the set 3 re-run below).
n_all = nt * p.o7.n_per_type + nbs * p.o7.n_bias + nt * p.o7.n_wake;
f_all = fullfile(res_dir, 'O7_runs.csv');  full = false;  new3 = false;
if exist(f_all, 'file') == 2
    Ra = read_rows_csv(f_all);
    full = numel(Ra) == n_all && all(ismember(1:3, [Ra.set]));
end
if full
    R = Ra(:);
    fprintf('All 880 O7 runs read from %s (full run, fixed scorer)\n', f_all);
else
R1 = read_rows_csv(fullfile(res_dir, 'O7_runs_set1.csv'));
R23 = read_rows_csv(fullfile(res_dir, 'O7_runs_sets23.csv'));
R = [R1(:); R23(:)];
% Set 3 from the fixed scorer: results/O7_runs_set3.csv, or else the plain
% results/O7_runs.csv when it holds only the 160 set-3 rows (the file that
% "o7_sets = 3; O7_fault_injection" writes).
f3 = fullfile(res_dir, 'O7_runs_set3.csv');
new3 = exist(f3, 'file') == 2;
if ~new3
    f3b = fullfile(res_dir, 'O7_runs.csv');
    if exist(f3b, 'file') == 2
        Rb = read_rows_csv(f3b);
        if numel(Rb) == nt * p.o7.n_wake && all([Rb.set] == 3)
            f3 = f3b;  new3 = true;
        end
    end
end
if new3
    R3 = read_rows_csv(f3);
    R = [R(~ismember([R.set], 3)); R3(:)];
    fprintf('Set 3 read from %s\n', f3);
else
    fprintf('Set 3 NOT re-run with the fixed scorer: no results/O7_runs_set3.csv, and results/O7_runs.csv is\n');
    fprintf('not a set-3-only file. Run "o7_sets = 3; O7_fault_injection" (delete results/O7_ckpt first).\n');
    fprintf('Until then the two set-3 checks below fail on purpose.\n');
end
end
new3 = new3 || full;
set_ = [R.set];  grp = [R.group];  sens = [R.sensors];
det = [R.detected] == 1;  iso = [R.isolated] == 1;  ind = [R.indicated] == 1;
msk = [R.masked] == 1;  tdet = [R.t_detect];  tind = [R.t_indicate];

%% A. Code checks (the CSVs are complete and match the pasted O7 output)
rows(end+1, :) = {'A  set 1 runs (8 types x 60)', nt * p.o7.n_per_type, sum(set_ == 1), 0};
rows(end+1, :) = {'A  set 2 runs (4 bias sizes x 60)', nbs * p.o7.n_bias, sum(set_ == 2), 0};
rows(end+1, :) = {'A  set 3 runs (8 types x 20)', nt * p.o7.n_wake, sum(set_ == 3), 0};
rows(end+1, :) = {'A  seeds unique over the 880 runs', numel(R), numel(unique([R.seed])), 0};
sd = zeros(1, numel(R));
for k = 1:numel(R), sd(k) = o7_seed(p, R(k).set, R(k).group, R(k).j); end
rows(end+1, :) = {'A  every seed = o7_seed(set, group, j)', 0, sum(sd ~= [R.seed]), 0};
% Counts from the pasted MATLAB O7 output (2026-12-18), main set, type order of p.flt.fault_types
ex_det = [55 16 60 57 57 54 60 59];  ex_iso = [51 12 60 50 42 54 60 28];  ex_deg = [32 0 44 8 6 51 44 30];
c_det = zeros(1, nt);  c_iso = c_det;  c_deg = c_det;
for g = 1:nt
    m = set_ == 1 & grp == g;
    c_det(g) = sum(det(m));  c_iso(g) = sum(iso(m));  c_deg(g) = sum(ind(m) & tind(m) <= lim + 1e-9);
end
rows(end+1, :) = {'A  set 1 detected per type = MATLAB run 2026-12-18', 0, sum(abs(c_det - ex_det)), 0};
rows(end+1, :) = {'A  set 1 isolated per type = MATLAB run 2026-12-18', 0, sum(abs(c_iso - ex_iso)), 0};
d24 = p.lamp.priority(1) == p.lamp.DEGRADED;   % D24: degraded above rear stop
if ~d24
    rows(end+1, :) = {'A  set 1 deg <= 300 ms per type = MATLAB run 2026-12-18', 0, sum(abs(c_deg - ex_deg)), 0};
else
    % D24 changes only the lamp, not the motion: detection and isolation must
    % still match the D17 run; degraded is never hidden, so masked = 0, and
    % at least as many runs show degraded within 300 ms.
    rows(end+1, :) = {'A  D24: no run masked by the rear stop', 0, sum(msk), 0};
    rows(end+1, :) = {'A  D24: deg <= 300 ms per type >= D17 run', 0, sum(c_deg < ex_deg), 0};
    fprintf('D24 (degraded above rear stop): deg <= 300 ms per type now [%s], D17 run [%s]\n', ...
        num2str(c_deg), num2str(ex_deg));
end
c_bs = zeros(1, nbs);
for g = 1:nbs, c_bs(g) = sum(det(set_ == 2 & grp == g)); end
rows(end+1, :) = {'A  bias sweep detected = 20/56/60/60 (MATLAB)', 0, sum(abs(c_bs - [20 56 60 60])), 0};
rows(end+1, :) = {'A  isolated only if detected', 0, sum(iso & ~det), 0};
rows(end+1, :) = {'A  masked only if detected and degraded not shown', 0, sum(msk & (~det | ind)), 0};
rows(end+1, :) = {'A  set 3 from the fixed scorer (O7_runs_set3.csv)', 1, yes(new3), 0};
rows(end+1, :) = {'A  bias sweep sizes as planned (A64)', 0, ...
                  sum(abs(abs([R(set_ == 2).size]) - bs([R(set_ == 2).group])) > 1e-6), 0};

fprintf('Step 9e O7 fault scoring   (%s)\n', p.version);
fprintf('%-56s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 96));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};  pass = abs(dv) <= rows{i, 4};  n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-56s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 96));

%% B. Main set per type (set 1): targets by the rule of three
S = struct('group', {}, 'item', {}, 'n', {}, 'ok', {}, 'fail', {}, 'pct', {}, 'bound95', {}, 'verdict', {});
fprintf('\nB  Main set (set 1, 60 runs per type): R4 targets, rule of three (SHOWN only with zero failures)\n');
fprintf('   %-13s %-18s %-26s %-22s %-24s %-24s %6s %5s %5s\n', 'type', 'detected (>=95 %)', ...
        'isolated: of n / of det', 'masked by rear stop', 'deg<=300ms from ref', 'deg<=300ms from detect', 'clear', 'cont', 'miss');
for g = 1:nt
    m = set_ == 1 & grp == g;  n = sum(m);
    nd = sum(det(m));  ni = sum(iso(m));
    rd = rule_of_three(n, n - nd, tgt_d);
    ri = rule_of_three(nd, nd - ni, tgt_i);                % isolation of the detected runs
    sc = m & det & ~msk;                                    % runs that should show degraded
    okA = sc & ind & tind <= lim + 1e-9;                    % from the reference time (rule used)
    okB = sc & ind & (tind - tdet) <= lim + 1e-9;           % from the confirmed detection
    fprintf('   %-13s %-18s %-26s %-22s %-24s %-24s %6d %5d %5d\n', types{g}, ...
            sprintf('%d/%d %s', nd, n, ifelse_str(rd.pass, 'SHOWN', 'no')), ...
            sprintf('%d/%d (%.0f%%) / %d/%d (%.0f%%)', ni, n, 100 * ni / n, ni, nd, 100 * ni / max(nd, 1)), ...
            sprintf('%d', sum(msk(m))), ...
            sprintf('%d/%d %s', sum(okA), sum(sc), ifelse_str(sum(okA) == sum(sc), 'SHOWN', 'no')), ...
            sprintf('%d/%d %s', sum(okB), sum(sc), ifelse_str(sum(okB) == sum(sc), 'SHOWN', 'no')), ...
            sum([R(m).clear_after_deg]), sum([R(m).contact]), sum([R(m).missed]));
    S(end+1) = s9e_row('main', [types{g} ' detection'], n, nd, rd);                  %#ok<SAGROW>
    S(end+1) = s9e_row('main', [types{g} ' isolation (of detected)'], nd, ni, ri);   %#ok<SAGROW>
    ri3 = rule_of_three(sum(sc), sum(sc) - sum(okA), tgt_d);
    ri3.pass = sum(okA) == sum(sc);   % Guide §6: "0 over the limit" in every fault run (no rate target)
    S(end+1) = s9e_row('main', [types{g} ' degraded <= 300 ms (from ref)'], sum(sc), sum(okA), ri3); %#ok<SAGROW>
end
mA = set_ == 1;
fprintf('   All 480: clear after degraded %d, contact %d (run with the stuck LiDAR, finding L1), missed %d, false %d\n', ...
        sum([R(mA).clear_after_deg]), sum([R(mA).contact]), sum([R(mA).missed]), sum([R(mA).false]));
fprintf('   masked = detected while the rear stop (red 2 Hz) is on and stays on: D17 keeps the rear stop above degraded,\n');
fprintf('   so the driver is already told to stop; these runs are not scored for the 300 ms indication.\n');
if d24, fprintf('   D24 (degraded above rear stop): degraded is never hidden, so masked must be 0.\n'); end

%% C. Bias >= 10 cm (the CA2 detection target) and the bias-size sweep
fprintf('\nC1 CA2 target "detect >= 95 %% of bias faults of 10 cm or more" (set 1 bias, 10-30 cm drawn, + set 2)\n');
mb = (set_ == 1 & grp == find(strcmp(types, 'bias'))) | set_ == 2;
nb = sum(mb);  nbd = sum(det(mb));  rb = rule_of_three(nb, nb - nbd, tgt_d);
fprintf('   %d of %d detected (%.1f %%): %s\n', nbd, nb, 100 * nbd / nb, rb.text);
S(end+1) = s9e_row('bias>=10', 'bias >= 10 cm detection (sets 1+2)', nb, nbd, rb);
fprintf('\nC2 Bias-size sweep (set 2, 60 runs per size; sensor and sign drawn, A64)\n');
fprintf('   %-7s %-14s %-14s %-12s %-24s %-14s %6s\n', 'size', 'detected', 'rangers', 'LiDAR', 'isolated (of detected)', 'deg<=300 ms', 'cont');
dr = zeros(1, nbs);  dl = dr;  da = dr;
for g = 1:nbs
    m = set_ == 2 & grp == g;  rg = m & sens <= p.rng.n;  lg = m & sens == p.rng.n + 1;
    sc = m & det & ~msk;  okA = sc & ind & tind <= lim + 1e-9;
    rr = rule_of_three(sum(m), sum(m & ~det), tgt_d);
    dr(g) = 100 * sum(det(rg)) / max(sum(rg), 1);  dl(g) = 100 * sum(det(lg)) / max(sum(lg), 1);  da(g) = 100 * sum(det(m)) / sum(m);
    fprintf('   %4.0f cm %-14s %-14s %-12s %-24s %-14s %6d\n', 100 * bs(g), ...
            sprintf('%d/%d %s', sum(det(m)), sum(m), ifelse_str(rr.pass, 'SHOWN', 'no')), ...
            sprintf('%d/%d', sum(det(rg)), sum(rg)), sprintf('%d/%d', sum(det(lg)), sum(lg)), ...
            sprintf('%d/%d (%.0f %%)', sum(iso(m)), sum(det(m)), 100 * sum(iso(m)) / max(sum(det(m)), 1)), ...
            sprintf('%d/%d', sum(okA), sum(sc)), sum([R(m).contact]));
    S(end+1) = s9e_row('bias sweep', sprintf('bias %.0f cm detection', 100 * bs(g)), sum(m), sum(det(m)), rr); %#ok<SAGROW>
end
fprintf('   Why: a ranger bias is seen only by Layer 4 (limit 14, A63: about 11-14 cm) or by Layer 3 (30 cm, CA2 §7.3,\n');
fprintf('   = the R3 worst case so healthy pairs do not trip it). A LiDAR bias is caught from 6 cm by the reference\n');
fprintf('   target (A57). So a single 10 cm ranger bias is below what CA2''s own limits can see (finding L5).\n');

%% D. Present at wake (set 3; reported, not judged, A65)
fprintf('\nD  Present at wake (set 3, 20 runs per type; times from when the faulty sensor first sees the container)\n');
fprintf('   %-13s %-10s %-10s %-11s %-20s %6s %6s %6s\n', 'type', 'detected', 'isolated', 'deg shown', 'deg<=300 ms (of shown)', 'clear', 'cont', 'miss');
for g = 1:nt
    m = set_ == 3 & grp == g;
    fprintf('   %-13s %-10s %-10s %-11s %-20s %6d %6d %6d\n', types{g}, sprintf('%d/%d', sum(det(m)), sum(m)), ...
            sprintf('%d/%d', sum(iso(m)), sum(m)), sprintf('%d/%d', sum(ind(m)), sum(m)), ...
            sprintf('%d/%d', sum(ind(m) & tind(m) <= lim + 1e-9), sum(ind(m))), ...
            sum([R(m).clear_after_deg]), sum([R(m).contact]), sum([R(m).missed]));
end
if ~new3
    fprintf('   WARNING: set 3 is from the file written before the 9e scorer fix: a run whose degraded never showed\n');
    fprintf('   is counted as shown at 0 s, so "deg shown" and "deg<=300 ms" above are NOT usable. Re-run set 3.\n');
end

%% E. Overall and findings (user decision 2026-12-18: report, design not changed)
fprintf('\nE  Overall, 880 fault runs: contact %d, clear after degraded %d, false fault before onset %d runs\n', ...
        sum([R.contact]), sum([R.clear_after_deg]), sum([R.pre_false] > 0));
fprintf('   R4 verdict: PARTLY MET. Shown: loss and disconnect (detection, isolation, 300 ms), point-loss isolation,\n');
fprintf('   never clear while degraded (880 runs). Not shown: bias >= 10 cm detection, stuck, drift, outliers,\n');
fprintf('   simultaneous, and no contact (1 run).\n');
fprintf('   Findings (Octave probes, 9e; experiments/P9e_probe_rows re-runs the exact rows in MATLAB):\n');
F = { ...
 'L1  Stuck LiDAR blind window: frozen with the true rear gap between the 1.0 m stop line and about 1.3 m, no layer acts and the truck reaches the platform (set 1 contact). The coverage check (D22, A60) needs a ranger to see the container 0.3 m past the frozen corner; the nearest ranger L1 sits at x = 1.0 m. Frozen at 1.3 m or more: caught, degraded 1.3-1.7 s later, truck stops at 0.46 m.'; ...
 'L2  Late degraded after a LiDAR exclusion: the A49 1 s switch-off hold keeps the rear stop on after CA2 §7.5 turns the rear warning off, so degraded shows about 1 s after the exclusion (10 runs, all with the LiDAR faulty). The lamp says stop meanwhile (safe), but the 300 ms limit is missed.'; ...
 'L3  Ranger + LiDAR faulty from wake: with the LiDAR wrong, Layer 3 has no reference, so a ranger fault can hide; in a probe the lateral gap fell to 0.12 m under lateral caution until degraded (set 3: 2 missed warnings, no contact).'; ...
 'L4  Stuck ranger: the frozen value stays true while the gap barely changes, so Layers 2-4 see nothing (set 1: stuck detected 16/60, mostly the LiDAR cases). Detection is late (median 5.9 s) and only once the truck has moved.'; ...
 'L5  Small ranger bias: 10 cm on a ranger is caught 10/50 (LiDAR 10/10). CA2 §7.3 sets the cross limit at the R3 worst case (30 cm) and the healthy ranger spread sets the Layer 4 limit (A63), so CA2''s target of 95 % at 10 cm is below what its own limits can detect. Detection reaches 95 % from 20 cm.'; ...
 'L6  LiDAR outliers: Layer 3 blames healthy rangers (20 wrong exclusions in 15 runs, none isolated); the lamp still shows degraded.'; ...
 'L7  Two sensors at once: with the LiDAR one of them, the vote cannot name both (A55); isolated 28/59 detected. Degraded still shows.'; ...
 'L8  Two false warnings (a -15 cm bias on L2; a drift on L4 from wake): the biased reading crosses a line before the layers exclude it (about 1.3 s). Probable cause, not yet confirmed in MATLAB.'};
for k = 1:numel(F), fprintf('   %s\n', F{k}); end

%% F. CSV and figure
f_csv = fullfile(res_dir, 'S9e_summary.csv');
write_rows_csv(S, f_csv);
fprintf('\nSaved %s\n', f_csv);
fig = figure('Visible', 'off', 'Position', [100 100 1100 420]);
subplot(1, 2, 1);
dm = c_det / p.o7.n_per_type * 100;  im = c_iso / p.o7.n_per_type * 100;
bar([dm; im]');  hold on;  plot([0.5 nt + 0.5], [95 95], 'r--', [0.5 nt + 0.5], [90 90], 'm--');  hold off;
set(gca, 'XTick', 1:nt, 'XTickLabel', strrep(types, '_', ' '));  ylim([0 105]);  grid on;  box on;
ylabel('% of runs');  legend({'detected', 'isolated', '95 %', '90 %'}, 'Location', 'southwest');
title('main set (60 runs per type)');
subplot(1, 2, 2);
plot(100 * bs, da, 'ko-', 100 * bs, dr, 'bs-', 100 * bs, dl, 'r^-', 'LineWidth', 1.2);
hold on;  plot([5 35], [95 95], 'r--');  hold off;
xlim([5 35]);  ylim([0 105]);  grid on;  box on;
xlabel('bias size (cm)');  ylabel('% detected');
legend({'all', 'rangers', 'LiDAR', '95 % target'}, 'Location', 'southeast');
title('bias-size sweep (60 runs per size)');
f_fig = fullfile(res_dir, 'S9e_fault_scoring.png');
print(fig, f_fig, '-dpng', '-r150');  close(fig);
fprintf('Saved %s\n', f_fig);
if n_fail == 0
    fprintf('All %d code checks PASSED (results above are reported, not judged by the script).\n', size(rows, 1));
else
    fprintf('%d of %d code checks FAILED.\n', n_fail, size(rows, 1));
end
