function [run, info] = align_start_y0(p, run)
% align_start_y0  Back-solve the start lateral position so the container ends
%   at the docked lateral gap p.dock.lat_gap_target (0.5 m, D9); the far rear
%   corner then overhangs the platform by about 0.2 m. Inputs: p, run struct
%   (any y0). Output: run with y0 replaced; info.passes, info.err (final
%   gap minus target of the last trial [m]).
%   Open loop: the x motion and all event triggers (t, x, rear_gap) do not
%   depend on y, so one trial run gives the exact lateral drift; shifting y0
%   by it is exact.
%   Closed loop (run.closed_loop, D13): the lamp, and so the stop point, depend
%   on y through the sensors. The trials use the same run with error-free
%   sensors ('nominal') and LiDAR phase 0, and repeat until the end gap is
%   within 1 mm of the target (at most 6 trials). Noisy runs from this start
%   end near, not exactly at, the target.

% Target (D9): the container point nearest the wall ends at the docked lateral
% gap p.dock.lat_gap_target. With yaw >= 0 that is the rear near corner; with
% yaw < 0 it is the front near corner, L sin(psi) lower (same rule as S5a pose).
closed = isfield(run, 'closed_loop') && ~isempty(run.closed_loop) && run.closed_loop;
trial_run = run;
if closed
    % First guess, cheap: open loop, no sensors, stop scripted at the true
    % 1.0 m rear gap (the stop point barely depends on y, so this is close).
    g = run;  g.closed_loop = false;  g.sensors = false;
    g.events = struct('type', 'stop', 'trigger', 'rear_gap', 'value', p.thr.rear_stop);
    trial_run.y0 = align_start_y0(p, g).y0;
    trial_run.sr = sensor_realisation(p, 'nominal');
    trial_run.lid_phase = 0;
end
n_max = 1 + 5 * closed;
info.passes = 0;  info.err = NaN;
for it = 1:n_max
    trial = simulate_run(p, trial_run);
    drift = trial.log.y(1) - trial.log.y(end);          % lateral move towards the wall
    psi_end = trial.log.psi(end);
    y_near_end = p.dock.lat_gap_target - min(0, run.L * sin(psi_end));
    info.passes = it;
    info.err = trial.log.lat_gap(end) - p.dock.lat_gap_target;
    if closed && it > 1 && abs(info.err) < 1e-3, break; end   % this start already ends on target
    trial_run.y0 = y_near_end + drift;
end
run.y0 = trial_run.y0;
end
