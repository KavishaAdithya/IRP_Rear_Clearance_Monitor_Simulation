% O1_typical_run  One typical reverse with a caution and a stop event.
%   Inputs: none (reads default_params). Output: printed summary and
%   results/O1_typical_run.png.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();

% Run inputs for this test case (angles and event points are run inputs, not
% design values; caution at rear x = 11 m, stop at the rear-stop gap 1.0 m).
x_start_rear = p.veh.farthest_corner_x;   % OPEN ITEM: treated as rear-corner start x
psi_deg = 1.5;  gamma_deg = 5;  x_caution = 11.0;

run = struct('x0', x_start_rear, 'y0', p.run.y0, ...
             'psi', deg2rad(psi_deg), 'gamma', deg2rad(gamma_deg), ...
             'v0', p.drv.approach_speed, 'L', p.veh.container_len_20ft);
run.events = struct('type',    {'caution', 'stop'}, ...
                    'trigger', {'x',       'rear_gap'}, ...
                    'value',   {x_caution, p.thr.rear_stop});

% Width-wise docking: choose y0 so the container ends at the 0.5 m docked gap (D9).
run = align_start_y0(p, run);
out = simulate_run(p, run);

ph = driver_model('phases', p);
fprintf('Typical run: f = %.4f, end = %s at t = %.2f s\n', out.f, out.reason, out.log.t(end));
fprintf('  start y0 (back-solved for alignment) = %.3f m\n', run.y0);

for i = 1:numel(out.event_log)
    e = out.event_log(i);
    fprintf('  %-7s event at t = %5.2f s, x = %6.3f m, rear gap = %6.3f m\n', ...
            e.type, e.t, e.x, e.rear_gap);
end

fprintf('  final: rear gap = %.3f m, lateral gap = %.3f m, phase = %s\n', ...
        out.log.rear_gap(end), out.log.lat_gap(end), ph.names{out.log.phase(end)});
yes_no = {'NO', 'YES'};

fprintf('  width-wise: target gap %.3f m, overhang %.3f m (limit %.2f m), dock acceptable (D9) = %s\n', ...
        p.dock.lat_gap_target, out.overhang, p.dock.overhang_max, yes_no{out.aligned + 1});

if out.log.lat_gap(end) < p.thr.lat_stop - 1e-9
    fprintf(['  NOTE: docked lateral gap %.3f m is inside the %.2f m lateral-stop zone; ' ...
             'the monitor would show lateral stop at a correct dock.\n'], ...
            out.log.lat_gap(end), p.thr.lat_stop);
end

res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
plot_run(out, p, fullfile(res_dir, 'O1_typical_run.png'));
fprintf('Saved %s\n', fullfile(res_dir, 'O1_typical_run.png'));
