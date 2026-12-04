function out = simulate_run(p, run)
% simulate_run  One reverse from start to end. Inputs: p, run struct (x0, y0 of the
%   rear corner nearest the wall, psi, gamma, v0, L, events). Output: struct out
%   with the logged time history, event log and end reason.
%   run.events(i) has fields: type ('caution'|'stop'), trigger ('t'|'x'|'rear_gap'),
%   value. An event fires once, at the first step where its condition is true.

state = struct('x', run.x0, 'y', run.y0, 'psi', run.psi, 'gamma', run.gamma);
drv = driver_model('init', p, run.v0);
ev = run.events;
fired = false(1, numel(ev));

nmax = round(p.sim.t_max / p.sim.dt) + 1;
lg = new_log(nmax);
k = 1;
lg = log_step(lg, k, 0, state, drv, run.L, p);
out.event_log = struct('type', {}, 't', {}, 'x', {}, 'y', {}, 'rear_gap', {});

while true
    reason = end_reason(lg, k, drv, p);
    if ~isempty(reason), break; end

    % Event check uses the state at the start of the step.
    [name, fired, out.event_log] = check_events(ev, fired, lg, k, out.event_log, p);
    [drv, ds] = driver_model('step', p, drv, name);
    state = truck_kinematics(state, ds, p);
    k = k + 1;
    lg = log_step(lg, k, (k - 1) * p.sim.dt, state, drv, run.L, p);
end

out.log = trim_log(lg, k);
out.reason = reason;
out.contact = strcmp(reason, 'contact');
out.run = run;
[s, f] = truck_kinematics(state, 0, p); %#ok<ASGLU>  only need f
out.f = f;
g_end = container_geometry(state, run.L, p);
out.aligned = g_end.aligned;            % both rear corners within platform width
end


function lg = new_log(n)
% Preallocate the time history.
z = zeros(n, 1);
lg = struct('t', z, 'x', z, 'y', z, 'psi', z, 'gamma', z, 'v', z, ...
            'phase', z, 'rear_gap', z, 'lat_gap', z, 'align_offset', z);
end


function lg = log_step(lg, k, t, state, drv, L, p)
% Store one row: time, rear corner position, angles, speed, phase, true gaps.
g = container_geometry(state, L, p);
lg.t(k) = t;            lg.x(k) = state.x;       lg.y(k) = state.y;
lg.psi(k) = state.psi;  lg.gamma(k) = state.gamma;
lg.v(k) = drv.v;        lg.phase(k) = drv.phase;
lg.rear_gap(k) = g.rear_gap;   lg.lat_gap(k) = g.lat_gap;
lg.align_offset(k) = g.align_offset;
end


function lg = trim_log(lg, k)
% Drop unused preallocated rows.
fn = fieldnames(lg);
for i = 1:numel(fn)
    lg.(fn{i}) = lg.(fn{i})(1:k);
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
