function run_pending(steps)
% run_pending  Run every MATLAB output still needed (2026-12-18), in order,
%   and save each script's printed output to results/logs/<name>.txt.
%   Usage (from the repo folder or anywhere):
%     run_pending          all steps below, in this order
%     run_pending(5:6)     only some steps (numbers as listed)
%   Each script runs in the base workspace (two of them start with "clear",
%   which cannot touch this function). If one script stops with an error,
%   the error is written to its log and the next step still runs.
%   Checkpoint folders are deleted before the batch that writes them, so
%   every batch starts fresh with the current code (v9). The steps:
%     1 O7_fault_injection     ~75 min  (all 880 fault runs; writes results/O7_runs.csv)
%     2 S9e_fault_scoring      seconds  (reads the full O7_runs.csv from step 1; set 1/2
%                                        counts must equal the 2026-12-18 MATLAB run)
%     3 S9b_fault_layers       ~15 min  (expect 48/48 after the v8 fix)
%     4 O2a_margins            ~8 min
%     5 O6, layers off         ~20 min  (writes results/O6_ckpt, used by step 6)
%     6 O6, layers on (9c)     ~26 min  (final R5/R8 and false faults)
%     7 O8_stress_cases        ~1 h
%     8 P9e_probe_rows         ~7 min   (optional probe of the O7 findings)
%     9 O2b_rear_caution_sweep longest  (1,050 runs; last so the rest is done first)
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(here);
res = fullfile(root, 'results');  logs = fullfile(res, 'logs');
if ~exist(res, 'dir'), mkdir(res); end
if ~exist(logs, 'dir'), mkdir(logs); end
S = { ...
  'O7_fault_injection',     'o7_sets = 1:3;',     {'O7_ckpt'},           'O7_fault_injection';
  'S9e_fault_scoring',      '',                   {},                    'S9e_fault_scoring';
  'S9b_fault_layers',       '',                   {},                    'S9b_fault_layers';
  'O2a_margins',            '',                   {},                    'O2a_margins';
  'O6_main_monte_carlo',    'o6_layers = false;', {'O6_ckpt'},           'O6_layers_off';
  'O6_main_monte_carlo',    'o6_layers = true;',  {'O6_ckpt_layers'},    'O6_layers_on';
  'O8_stress_cases',        '',                   {'O8_ckpt'},           'O8_stress_cases';
  'P9e_probe_rows',         '',                   {},                    'P9e_probe_rows';
  'O2b_rear_caution_sweep', '',                   {'O2b_ckpt'},          'O2b_rear_caution_sweep'};
if nargin < 1 || isempty(steps), steps = 1:size(S, 1); end
need = {'O7_runs_set1.csv', 'O7_runs_sets23.csv', 'O7_runs_set3.csv'};
miss = need(~cellfun(@(f) exist(fullfile(res, f), 'file') == 2, need));
if any(steps == 2) && ~any(steps == 1) && ~isempty(miss) && exist(fullfile(res, 'O7_runs.csv'), 'file') ~= 2
    fprintf('results/ is missing %s (committed inputs of S9e).\n', strjoin(miss, ', '));
    fprintf('Restore them with:  !git checkout -- results   (or include step 1, the O7 run).\n');
    steps(steps == 2) = [];
end
t_all = tic;  status = cell(size(S, 1), 1);
for s = steps
    name = S{s, 1};  logf = fullfile(logs, [S{s, 4} '.txt']);
    for k = 1:numel(S{s, 3})
        d = fullfile(res, S{s, 3}{k});
        if exist(d, 'dir'), rmdir(d, 's'); end
    end
    if exist(logf, 'file'), delete(logf); end
    fprintf('\n=== step %d: %s %s (log: results/logs/%s.txt) ===\n', s, name, S{s, 2}, S{s, 4});
    t0 = tic;
    diary(logf);
    try
        evalin('base', 'clear');
        if ~isempty(S{s, 2}), evalin('base', S{s, 2}); end
        evalin('base', name);
        status{s} = sprintf('done in %.0f s', toc(t0));
    catch err
        fprintf('\nERROR in %s: %s\n', name, err.message);
        status{s} = ['ERROR: ' err.message];
    end
    diary('off');
    fprintf('=== step %d %s: %s ===\n', s, S{s, 4}, status{s});
end
fprintf('\nrun_pending summary (%.0f min in all):\n', toc(t_all) / 60);
for s = steps, fprintf('  %d %-24s %s\n', s, S{s, 4}, status{s}); end
fprintf('Logs in %s. Send me the logs and: results/O7_runs.csv, results/O6_runs.csv, results/O6_runs_layers.csv, results/O8_runs.csv, results/O2b_sweep.csv.\n', logs);
end
