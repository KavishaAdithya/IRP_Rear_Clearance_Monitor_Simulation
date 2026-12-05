% O1_validate_model  Runs the O1 checks a-f on the truck and driver model.
%   Inputs: none (reads default_params). Output: printed table of expected vs
%   model values with PASS/FAIL; stops with an error if any check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'));
p = default_params();
tol = p.val.tol;

% Common test run. y0 and the event time are TEST INPUTS ONLY: no check result
% depends on them (all checks use differences). Start x is the open item x_r.
x_start_rear = p.veh.farthest_corner_x;   % OPEN ITEM: treated as rear-corner start x
base = struct('x0', x_start_rear, 'y0', p.run.y0, ...
              'psi', p.veh.yaw_max, 'gamma', p.veh.articulation_max, ...
              'v0', p.drv.approach_speed, 'L', p.veh.container_lengths(end), ...
              'events', struct('type', {}, 'trigger', {}, 'value', {}));
t_event = 1.0;   % event time for checks b-d [s]

rows = {};   % each row: {name, expected, model}

% a. Drift factor: lateral move of the rear corner for 1 m of reverse.
s0 = struct('x', 0, 'y', 0, 'psi', p.veh.yaw_max, 'gamma', p.veh.articulation_max);
s1 = truck_kinematics(s0, 1.0, p);
rows(end+1, :) = {'a  f (m per m reversed)', p.val.f, s0.y - s1.y};

% b + d. Stop event at constant speed: stopping distance and lateral closing.
for i = 1:numel(p.val.stop_dist_speeds_kmh)
    kmh = p.val.stop_dist_speeds_kmh(i);
    r = base;  r.v0 = kmh / 3.6;
    r.events = struct('type', 'stop', 'trigger', 't', 'value', t_event);
    o = simulate_run(p, r);
    e = o.event_log(1);
    d_model = e.x - o.log.x(end);
    rows(end+1, :) = {sprintf('b  stop dist @ %g km/h (m)', kmh), p.val.stop_dist(i), d_model}; %#ok<SAGROW>
    rows(end+1, :) = {sprintf('d  lat closing @ %g km/h (m)', kmh), ...
                      p.val.f * p.val.stop_dist(i), e.y - o.log.y(end)}; %#ok<SAGROW>
    assert(strcmp(o.reason, 'stopped'), 'Check b run did not end stopped.');
end

% c. Caution event: distance from the event until the crawl speed is reached.
r = base;
r.events = struct('type', 'caution', 'trigger', 't', 'value', t_event);
o = simulate_run(p, r);
e = o.event_log(1);
i_crawl = find(o.log.v <= p.drv.crawl_speed + 1e-12, 1, 'first');
% Crawl speed is reached part-way through step i_crawl. Remove the crawl
% motion after that instant, so the distance ends exactly when crawl is reached.
t_reach = o.log.t(i_crawl - 1) + (o.log.v(i_crawl - 1) - p.drv.crawl_speed) / p.drv.decel;
x_reach = o.log.x(i_crawl) + p.drv.crawl_speed * (o.log.t(i_crawl) - t_reach);
rows(end+1, :) = {'c  slow-down 4->1 km/h (m)', p.val.slowdown_dist, e.x - x_reach};

% e. Straight reverse, psi = gamma = 0: no lateral drift (stop event so it ends).
r = base;  r.psi = 0;  r.gamma = 0;
r.events = struct('type', 'stop', 'trigger', 't', 'value', t_event);
o = simulate_run(p, r);
rows(end+1, :) = {'e  drift, psi=gamma=0 (m)', 0, o.log.y(1) - o.log.y(end)};

% f. Forced contact: no event at all, so the truck must hit the platform.
r = base;
o = simulate_run(p, r);
ok_f = o.contact && o.log.rear_gap(end) <= p.score.contact_gap;
rows(end+1, :) = {'f  contact flagged (1 = yes)', 1, double(ok_f)};

% Print table.
fprintf('\nO1 model validation   (%s, tol = %.3f)\n', p.version, tol);
fprintf('%-32s %10s %10s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 72));
n_fail = 0;
for i = 1:size(rows, 1)
    diffv = rows{i, 3} - rows{i, 2};
    pass = abs(diffv) <= tol;
    n_fail = n_fail + ~pass;
    res = 'PASS';  if ~pass, res = 'FAIL'; end
    fprintf('%-32s %10.4f %10.4f %10.4f  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, diffv, res);
end
fprintf('%s\n', repmat('-', 1, 72));
fprintf('Check f end: rear gap = %.4f m, reason = %s, t = %.2f s\n', ...
        o.log.rear_gap(end), o.reason, o.log.t(end));
if n_fail > 0
    error('O1 validation: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));
