function run = align_start_y0(p, run)
% align_start_y0  Back-solve the start lateral position so the container ends
%   at the docked lateral gap p.dock.lat_gap_target (0.5 m, D9); the far rear
%   corner then overhangs the platform by about 0.2 m. Inputs: p, run struct
%   (any y0). Output: run with y0 replaced.
%   The x motion and all event triggers (t, x, rear_gap) do not depend on y, so
%   one trial run gives the exact lateral drift; shifting y0 by it is exact.

trial = simulate_run(p, run);
drift = trial.log.y(1) - trial.log.y(end);      % lateral move towards the wall

% Target (D9): the container point nearest the wall ends at the docked lateral
% gap p.dock.lat_gap_target. With yaw >= 0 that is the rear near corner; with
% yaw < 0 it is the front near corner, L sin(psi) lower (same rule as S5a pose).
psi_end = trial.log.psi(end);
y_near_end = p.dock.lat_gap_target - min(0, run.L * sin(psi_end));
run.y0 = y_near_end + drift;
end
