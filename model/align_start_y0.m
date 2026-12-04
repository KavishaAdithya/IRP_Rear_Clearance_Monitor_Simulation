function run = align_start_y0(p, run)
% align_start_y0  Back-solve the start lateral position so the container ends
%   centred on the platform width. Inputs: p, run struct (any y0). Output: run
%   with y0 replaced.
%   The x motion and all event triggers (t, x, rear_gap) do not depend on y, so
%   one trial run gives the exact lateral drift; shifting y0 by it is exact.

trial = simulate_run(p, run);
drift = trial.log.y(1) - trial.log.y(end);      % lateral move towards the wall

% Target: rear-face centre on the platform centreline at the end pose.
psi_end = trial.log.psi(end);
y_near_end = p.site.platform_y_centre - 0.5 * p.veh.container_width * cos(psi_end);
run.y0 = y_near_end + drift;
end
