% P9e_probe_rows  Step 9e: look inside the O7 runs that need an explanation.
%   A probe, not a result: it re-runs chosen O7 rows exactly as
%   O7_fault_injection did and prints a timeline from the fault onset
%   (true rear gap, the monitor's rear estimate, true lateral gap, lamp,
%   excluded sensors, ranger valid flags). Run it on the machine that made
%   O7_runs.csv (MATLAB draws differ from Octave's, A8).
%   Rows (set, group, j) = the CSV columns 'set', 'group', 'j':
%     run 104 (stuck LiDAR, contact), slow LiDAR exclusions (bias, point loss,
%     simultaneous), the false warning on a 15 cm ranger bias, the drift at
%     wake, the two simultaneous faults at wake with missed warnings.
%   Option: p9e_rows = [set group j; ...] to choose other rows.
clc;
if ~exist('p9e_rows', 'var') || isempty(p9e_rows)
    p9e_rows = [1 2 45;      % stuck LiDAR, contact (run 104)
                1 1 31;      % bias on LiDAR, degraded 1.2 s after detection
                1 6 21;      % LiDAR point loss, degraded late
                1 8 9;       % simultaneous 15, degraded late
                1 8 40;      % simultaneous 15, degraded late
                2 2 23;      % -15 cm bias on L2, false warning
                3 4 1;       % drift on L4 at wake, false warning
                3 8 5;       % simultaneous 25 at wake, missed
                3 8 15];     % simultaneous 35 at wake, missed
end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), fullfile(root, 'sensors'), ...
        fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
p.sens.lid_perfect = false;  p.sens.rng_perfect = false;  p.flt.layers_on = true;
for r = 1:size(p9e_rows, 1)
    fprintf('\n=== row set %d group %d j %d ===\n', p9e_rows(r, :));
    [out, ~, row] = o7_probe(p, p9e_rows(r, 1), p9e_rows(r, 2), p9e_rows(r, 3));
    fprintf('  %s sensors %d size %.3f: detected %d (t %.2f s) isolated %d indicated %d (t %.2f s) contact %d false %d missed %d\n', ...
            row.type, row.sensors, row.size, row.detected, row.t_detect, row.isolated, row.indicated, ...
            row.t_indicate, row.contact, row.false, row.missed);
end
clear p9e_rows
