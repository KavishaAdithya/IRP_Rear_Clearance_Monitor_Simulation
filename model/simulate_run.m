function out = simulate_run(p, run)
% simulate_run  One reverse from start to end. Inputs: p, run struct (x0, y0 of the
%   rear corner nearest the wall, psi, gamma, v0, L, events, optional sensors).
%   Output: struct out with the logged time history, event log and end reason.
%   run.events(i) has fields: type ('caution'|'stop'), trigger ('t'|'x'|'rear_gap'),
%   value. An event fires once, at the first step where its condition is true.
%   run.sensors (default false): when true, the wall rangers are read every step
%   (100 Hz) and the LiDAR every p.sim.lid_every steps (10 Hz). Readings are only
%   logged here; nothing feeds back to the driver until the monitor exists.
%   Step 4 (p.sens.perfect = false): optional run.seed (rng seed, set first, so
%   the run is reproducible) and run.sens_real (draw_sensor_realisation struct;
%   drawn at random when missing). The LiDAR is a rotating scan
%   (lidar_scanner) when p.sens.lidar_rotating is true.

if ~isfield(run, 'sensors') || isempty(run.sensors), run.sensors = false; end
if isfield(run, 'seed') && ~isempty(run.seed), rng(run.seed); end
bay = bay_geometry(p);

state = struct('x', run.x0, 'y', run.y0, 'psi', run.psi, 'gamma', run.gamma);
drv = driver_model('init', p, run.v0);
ev = run.events;
fired = false(1, numel(ev));

nmax = round(p.sim.t_max / p.sim.dt) + 1;
lg = new_log(nmax, p.rng.n);
sl = new_scan_log(run, nmax, p);
k = 1;
[lg, sl] = log_step(lg, sl, k, 0, state, drv, run, bay, p);
out.event_log = struct('type', {}, 't', {}, 'x', {}, 'y', {}, 'rear_gap', {});

while true
    reason = end_reason(lg, k, drv, p);
    if ~isempty(reason), break; end

    % Event check uses the state at the start of the step.
    [name, fired, out.event_log] = check_events(ev, fired, lg, k, out.event_log, p);
    [drv, ds] = driver_model('step', p, drv, name);
    state = truck_kinematics(state, ds, p);
    k = k + 1;
    [lg, sl] = log_step(lg, sl, k, (k - 1) * p.sim.dt, state, drv, run, bay, p);
end

out.log = trim_log(lg, k);
out.scans = trim_scans(sl);
out.sens_real = sl.sr;
out.reason = reason;
out.contact = strcmp(reason, 'contact');
out.run = run;
[s, f] = truck_kinematics(state, 0, p); %#ok<ASGLU>  only need f
out.f = f;
g_end = container_geometry(state, run.L, p);
out.aligned = g_end.aligned;            % both rear corners within platform width
end


function lg = new_log(n, n_rng)
% Preallocate the time history.
z = zeros(n, 1);  zr = NaN(n, n_rng);
lg = struct('t', z, 'x', z, 'y', z, 'psi', z, 'gamma', z, 'v', z, ...
            'phase', z, 'rear_gap', z, 'lat_gap', z, 'align_offset', z, ...
            'lat_gap_rng', zr, 'rng_range', zr, 'rng_valid', false(n, n_rng), ...
            'rng_amp', zr, 'rng_status', zr, 'rng_true', zr);
end


function sl = new_scan_log(run, nmax, p)
% Sensor state and LiDAR scan store. mode: 'off', 'perfect' (step 3 store,
% preallocated, ranges as single) or 'real' (step 4: scans kept in a cell list,
% since the number of points per scan varies with the scan rate).
sl.on = run.sensors;  sl.n = 0;  sl.sr = [];
if ~sl.on, sl.mode = 'off'; return; end
if ~p.sens.perfect
    sl.mode = 'real';
    if isfield(run, 'sens_real') && ~isempty(run.sens_real)
        sl.sr = run.sens_real;
    else
        sl.sr = draw_sensor_realisation(p, scenario_ranges(p), 'random');
    end
    sl.rotating = p.sens.lidar_rotating;
    if sl.rotating, sl.ls = lidar_scanner('init', p, sl.sr); end
    sl.cells = cell(1, 0);
    return;
end
sl.mode = 'perfect';
ns = floor((nmax - 1) / p.sim.lid_every) + 1;
sl.t = zeros(ns, 1);  sl.k = zeros(ns, 1);
sl.range = NaN(ns, p.lid.points_per_scan, 'single');
sl.angle = (0:p.lid.points_per_scan-1) * (2 * pi / p.lid.points_per_scan);
end


function [lg, sl] = log_step(lg, sl, k, t, state, drv, run, bay, p)
% Store one row: time, rear corner position, angles, speed, phase, true gaps,
% and (when sensors are on) the sensor readings for this step.
g = container_geometry(state, run.L, p);
lg.t(k) = t;            lg.x(k) = state.x;       lg.y(k) = state.y;
lg.psi(k) = state.psi;  lg.gamma(k) = state.gamma;
lg.v(k) = drv.v;        lg.phase(k) = drv.phase;
lg.rear_gap(k) = g.rear_gap;   lg.lat_gap(k) = g.lat_gap;
lg.align_offset(k) = g.align_offset;
lg.lat_gap_rng(k, :) = g.lat_gap_rng;

if ~sl.on, return; end
[rd, rdd] = ranger_model(g, bay, p, sl.sr);
lg.rng_range(k, :) = rd.range;
lg.rng_valid(k, :) = rd.valid;
lg.rng_amp(k, :) = rd.amp;
lg.rng_status(k, :) = rd.status;
lg.rng_true(k, :) = rdd.r_true;

if strcmp(sl.mode, 'perfect')
    if mod(k - 1, p.sim.lid_every) == 0          % LiDAR scan on every 10th step
        sc = lidar_model(g, bay, p);
        sl.n = sl.n + 1;
        sl.t(sl.n) = t;  sl.k(sl.n) = k;
        sl.range(sl.n, :) = single(sc.range);
    end
    return;
end

% Realistic LiDAR.
done = false;
if sl.rotating
    [sl.ls, done, sc, scd] = lidar_scanner('step', p, sl.ls, g, bay, t);
elseif mod(k - 1, p.sim.lid_every) == 0          % instant scan on every 10th step
    [sc, scd] = lidar_model(g, bay, p, sl.sr);
    sc.t = t * ones(size(sc.angle));  sc.t_stamp = t;
    sc.n_pts = numel(sc.angle);  sc.n_valid = nnz(sc.valid);
    done = true;
end
if done
    sl.n = sl.n + 1;
    sl.cells{sl.n} = struct('k', k, 't_stamp', sc.t_stamp, 'n_pts', sc.n_pts, ...
        'n_valid', sc.n_valid, 'angle', single(sc.angle), 'range', single(sc.range), ...
        'amp', single(sc.amp), 't', sc.t, 'r_true', single(scd.r_true), ...
        'is_cont', scd.is_cont);
end
end


function lg = trim_log(lg, k)
% Drop unused preallocated rows.
fn = fieldnames(lg);
for i = 1:numel(fn)
    lg.(fn{i}) = lg.(fn{i})(1:k, :);
end
end


function sc = trim_scans(sl)
% Scan store without unused rows ([] when sensors are off).
% 'perfect': t, k, angle (1 x N), range (ns x N).
% 'real': t (= t_stamp, scan end), k (step it was published), n_pts, n_valid,
% and ns x W matrices padded with NaN (false for is_cont): angle, range, amp,
% t_pt (sample times), r_true and is_cont (verification only).
switch sl.mode
    case 'off'
        sc = [];
    case 'perfect'
        sc = struct('t', sl.t(1:sl.n), 'k', sl.k(1:sl.n), ...
                    'angle', sl.angle, 'range', sl.range(1:sl.n, :));
    case 'real'
        ns = sl.n;
        if ns == 0
            C = struct('k', {}, 't_stamp', {}, 'n_pts', {}, 'n_valid', {});
        else
            C = [sl.cells{:}];
        end
        W = max([C.n_pts, 0]);
        sc.t = [C.t_stamp]';  sc.k = [C.k]';
        sc.n_pts = [C.n_pts]';  sc.n_valid = [C.n_valid]';
        sc.angle = NaN(ns, W, 'single');  sc.range = NaN(ns, W, 'single');
        sc.amp = NaN(ns, W, 'single');    sc.t_pt = NaN(ns, W);
        sc.r_true = NaN(ns, W, 'single'); sc.is_cont = false(ns, W);
        for j = 1:ns
            m = C(j).n_pts;
            sc.angle(j, 1:m) = C(j).angle;   sc.range(j, 1:m) = C(j).range;
            sc.amp(j, 1:m) = C(j).amp;       sc.t_pt(j, 1:m) = C(j).t;
            sc.r_true(j, 1:m) = C(j).r_true; sc.is_cont(j, 1:m) = C(j).is_cont;
        end
end
end


function reason = end_reason(lg, k, drv, p)
% Run ends on contact, standstill after a stop, or the time guard.
reason = '';
if lg.rear_gap(k) <= p.score.contact_gap
    reason = 'contact';
elseif drv.v <= 0 && drv.v_cmd <= 0
    reason = 'stopped';
elseif lg.t(k) >= p.sim.t_max - 0.5 * p.sim.dt
    reason = 'timeout';
end
end


function [name, fired, elog] = check_events(ev, fired, lg, k, elog, p)
% Return the event that fires this step ('' if none). If two fire in the same
% step, the stop is used (it is the stricter one).
name = '';
for i = 1:numel(ev)
    if fired(i), continue; end
    switch ev(i).trigger
        case 't',        hit = lg.t(k) >= ev(i).value - 0.5 * p.sim.dt;  % half-step margin for round-off
        case 'x',        hit = lg.x(k) <= ev(i).value;
        case 'rear_gap', hit = lg.rear_gap(k) <= ev(i).value;
        otherwise, error('simulate_run: unknown trigger %s', ev(i).trigger);
    end
    if hit
        fired(i) = true;
        elog(end+1) = struct('type', ev(i).type, 't', lg.t(k), 'x', lg.x(k), ...
                             'y', lg.y(k), 'rear_gap', lg.rear_gap(k)); %#ok<AGROW>
        if isempty(name) || strcmp(ev(i).type, 'stop')
            name = ev(i).type;
        end
    end
end
end
