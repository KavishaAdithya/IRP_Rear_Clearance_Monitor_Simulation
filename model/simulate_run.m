function out = simulate_run(p, run)
% simulate_run  One reverse from start to end. Inputs: p, run struct (x0, y0 of the
%   rear corner nearest the wall, psi, gamma, v0, L, events, optional sensors).
%   Output: struct out with the logged time history, event log and end reason.
%   run.events(i) has fields: type ('caution'|'stop'), trigger ('t'|'x'|'rear_gap'),
%   value. An event fires once, at the first step where its condition is true.
%   run.sensors (default false): when true, the wall rangers are read every step
%   (100 Hz) and the LiDAR every p.sim.lid_every steps (10 Hz). Readings are only
%   logged here; nothing feeds back to the driver until the monitor exists.
%   run.sr (optional): sensor_realisation for this run; default 'nominal'.
%   run.lid_phase (optional, realistic LiDAR only): integer 0-9, the step in each
%   10-step cycle at which a scan is delivered (timing phase, sweep S6). The
%   first scan is delivered once a full rotation (10 steps) has been logged.
%   run.closed_loop (default false, step 5c): the monitor (monitor_step) runs
%   on each step's sensor readings and its lamp drives the driver: first
%   caution -> crawl, first stop or degraded -> stop (D12). The driver reacts
%   1.8 s after the lamp (no 0.5 s allowance, D11). Needs run.sensors = true;
%   scripted events are refused, so the truth cannot reach the driver.
%   The lamp is logged in out.log.lamp (NaN when the loop is open). The
%   monitor's own readings are kept in out.mon (closed loop only, same field
%   names as monitor_replay's E) so score_run can find the MEASURED crossing
%   without re-running the monitor: t, lamp, w_rng_c, w_rng_s (K x 4 ranger
%   flags before delay), scan_t, scan_k, lid_ok, rear_gap, corner_gap, t_meas.
%   p.drv.lat_stop_rule = 'correct' (step 5d, D16): the first lateral stop
%   makes the driver stop; at standstill the heading is straightened (psi and
%   gamma ramp linearly to 0 over the p.drv.resume_delay pause, about the near
%   rear corner, A35); then the driver reverses on at crawl (A36, A37) under
%   the steady red (A34). The run ends at standstill only after the final stop
%   (rear stop or degraded).
%   run.fault (optional, step 9a): fault struct array (fault_draw, with t_on
%   set) applied by fault_inject between the sensor models and the monitor.
%   The monitor and the log readings are the FAULTY readings; the truth of
%   which sensor is faulty is logged in out.log.flt (K x 5: L1-L4, LiDAR)
%   for scoring only, and out.log.rng_rx (K x 4) says whether a ranger
%   frame arrived. out.fault = run.fault. With p.flt.layers_on (step 9b) the
%   monitor's fault state is logged: out.log.excl (K x 5 sensor excluded),
%   out.log.unisol (K x 1), and out.flt (final fault_layers state).
%   run.t_hold (optional, step 9d, default 0): after the final stop the run
%   goes on this long at standstill (sensors and monitor still running), so
%   a fault that starts late can still be detected (A66).
%   out.log.corr: 0 none, 1 braking for the lateral stop, 2 at rest,
%   straightening and waiting, 3 resumed. out.corr: pose at standstill, when
%   the straightening starts (empty if none).

if ~isfield(run, 'sensors') || isempty(run.sensors), run.sensors = false; end
if ~isfield(run, 'sr') || isempty(run.sr), run.sr = sensor_realisation(p, 'nominal'); end
if ~isfield(run, 'lid_phase') || isempty(run.lid_phase), run.lid_phase = 0; end
if ~isfield(run, 'closed_loop') || isempty(run.closed_loop), run.closed_loop = false; end
if ~isfield(run, 'fault'), run.fault = []; end
if ~isfield(run, 't_hold') || isempty(run.t_hold), run.t_hold = 0; end
if ~isfield(run, 'events'), run.events = struct('type', {}, 'trigger', {}, 'value', {}); end
if run.closed_loop
    assert(run.sensors, 'simulate_run: closed loop needs run.sensors = true.');
    assert(isempty(run.events), 'simulate_run: closed loop takes no scripted events (lamp only).');
end
bay = bay_geometry(p);
fs = fault_inject('init', p, run.fault);

state = struct('x', run.x0, 'y', run.y0, 'psi', run.psi, 'gamma', run.gamma);
if run.closed_loop
    drv = driver_model('init', p, run.v0, p.drv.lamp_allowance);   % D11
    mon = monitor_init(p);
else
    drv = driver_model('init', p, run.v0);
    mon = [];
end
ev = run.events;
fired = false(1, numel(ev));
lamp_fired = false(1, 3);                       % [caution, lateral stop, final stop] sent (lamp_to_event)
t_still = NaN;                                  % start of the final standstill (run.t_hold)
cs = 0;  n_wait = 0;                            % correction state (5d), steps waited
psi_c = 0;  gam_c = 0;                          % heading at standstill, ramped to 0 (A35)
n_resume = round(p.drv.resume_delay / p.sim.dt);
out.corr = [];
f0 = sin(run.psi) + (p.veh.L3 / p.veh.L2) * sin(run.gamma);

nmax = round(p.sim.t_max / p.sim.dt) + 1;
lg = new_log(nmax, p.rng.n);
sl = new_scan_log(run.sensors, nmax, p);
k = 1;
[lg, sl, fs] = log_step(lg, sl, fs, k, 0, state, drv, run, bay, p);
lg.corr(k) = cs;
if run.closed_loop, [mon, lg, sl] = monitor_at(mon, lg, sl, k, p); end
out.event_log = struct('type', {}, 't', {}, 'x', {}, 'y', {}, 'rear_gap', {});

while true
    reason = end_reason(lg, k, drv, ~run.closed_loop || lamp_fired(3), p);
    if strcmp(reason, 'stopped') && run.t_hold > 0          % stay at standstill a while (A66)
        if isnan(t_still), t_still = lg.t(k); end
        if lg.t(k) - t_still < run.t_hold - 1e-9, reason = ''; end
    end
    if ~isempty(reason), break; end

    % Event check uses the state at the start of the step.
    if run.closed_loop
        [name, lamp_fired, out.event_log] = lamp_event(lg, k, lamp_fired, out.event_log, p);
        if strcmp(name, 'lat_stop'), cs = 1; end
        if cs == 2 && ~lamp_fired(3)            % at rest: straighten, wait, then resume (A36)
            n_wait = n_wait + 1;
            % Linear ramp about the near rear corner (A35): psi and gamma reach 0
            % on the step the driver may move again, so he resumes straight.
            fr = max(0, 1 - n_wait / n_resume);
            state.psi = psi_c * fr;  state.gamma = gam_c * fr;
            if n_wait >= n_resume && isempty(name)
                name = 'resume';  cs = 3;
                out.event_log(end+1) = struct('type', 'resume', 't', lg.t(k), 'x', lg.x(k), ...
                                              'y', lg.y(k), 'rear_gap', lg.rear_gap(k));
            end
        end
    else
        [name, fired, out.event_log] = check_events(ev, fired, lg, k, out.event_log, p);
    end
    [drv, ds] = driver_model('step', p, drv, name);
    state = truck_kinematics(state, ds, p);
    if cs == 1 && drv.v <= 0 && drv.v_cmd <= 0 && ~lamp_fired(3)
        % Standstill after the lateral stop: start straightening about the near
        % rear corner (A35), spread over the resume pause (A36). state.y is
        % that corner, so the gap does not change.
        psi_c = state.psi;  gam_c = state.gamma;  cs = 2;  n_wait = 0;
        out.corr = struct('t', k * p.sim.dt, 'x', state.x, 'y', state.y, ...
                          'psi_before', lg.psi(k), 'gamma_before', lg.gamma(k));
    end
    k = k + 1;
    [lg, sl, fs] = log_step(lg, sl, fs, k, (k - 1) * p.sim.dt, state, drv, run, bay, p);
    lg.corr(k) = cs;
    if run.closed_loop, [mon, lg, sl] = monitor_at(mon, lg, sl, k, p); end
end

out.log = trim_log(lg, k);
out.scans = trim_scans(sl);
if run.closed_loop
    ns = sl.n;
    out.mon = struct('t', out.log.t, 'lamp', out.log.lamp, 'w_rng_c', out.log.w_rng_c, ...
                     'w_rng_s', out.log.w_rng_s, 'scan_t', sl.t(1:ns), 'scan_k', sl.k(1:ns), ...
                     'lid_ok', sl.est.lid_ok(1:ns), 'rear_gap', sl.est.rear_gap(1:ns), ...
                     'corner_gap', sl.est.corner_gap(1:ns), 't_meas', sl.est.t_meas(1:ns));
end
out.reason = reason;
out.contact = strcmp(reason, 'contact');
out.run = run;
out.fault = run.fault;
out.flt = [];  if run.closed_loop && p.flt.layers_on, out.flt = mon.flt; end
[s, f] = truck_kinematics(state, 0, p); %#ok<ASGLU>  only need f
out.f = f;                              % drift factor at the end (0 after a correction)
out.f0 = f0;                            % drift factor at the start
out.n_corr = double(~isempty(out.corr));
out.lat_gap_end = out.log.lat_gap(end);
g_end = container_geometry(state, run.L, p);
out.aligned = g_end.aligned;            % near corner on platform, overhang <= limit (D9)
out.overhang = g_end.overhang;          % far rear corner past the platform far edge [m]
out.off_target = ~g_end.aligned;        % dock outside the D9 limits (not a safety failure)
end


function lg = new_log(n, n_rng)
% Preallocate the time history.
z = zeros(n, 1);  zr = NaN(n, n_rng);
lg = struct('t', z, 'x', z, 'y', z, 'psi', z, 'gamma', z, 'v', z, ...
            'phase', z, 'rear_gap', z, 'lat_gap', z, 'align_offset', z, ...
            'lat_gap_rng', zr, 'rng_range', zr, 'rng_valid', false(n, n_rng), ...
            'rng_amp', zr, 'rng_status', zr, 'rng_rx', true(n, n_rng), 'flt', false(n, n_rng + 1), ...
            'lamp', NaN(n, 1), 'corr', z, 'excl', false(n, n_rng + 1), 'unisol', false(n, 1), ...
            'w_rng_c', false(n, n_rng), 'w_rng_s', false(n, n_rng));
end


function sl = new_scan_log(on, nmax, p)
% Preallocate the LiDAR scan store (ranges kept as single to save memory).
sl.on = on;  sl.n = 0;
if ~on, return; end
ns = floor((nmax - 1) / p.sim.lid_every) + 1;
sl.t = zeros(ns, 1);  sl.k = zeros(ns, 1);
sl.range = NaN(ns, p.lid.points_per_scan, 'single');
sl.angle = (0:p.lid.points_per_scan-1) * (2 * pi / p.lid.points_per_scan);
sl.t_offset = zeros(1, p.lid.points_per_scan);
sl.ang_off = zeros(ns, 1);   % step 4d: grid offset of each scan; sample angle = angle + ang_off
z = NaN(ns, 1);              % step 6: monitor estimate of each scan (closed loop only)
sl.est = struct('lid_ok', false(ns, 1), 'rear_gap', z, 'corner_gap', z, 't_meas', z);
end


function [lg, sl, fs] = log_step(lg, sl, fs, k, t, state, drv, run, bay, p)
% Store one row: time, rear corner position, angles, speed, phase, true gaps,
% and (when sensors are on) the sensor readings for this step, after the
% fault injector (step 9a).
g = container_geometry(state, run.L, p);
lg.t(k) = t;            lg.x(k) = state.x;       lg.y(k) = state.y;
lg.psi(k) = state.psi;  lg.gamma(k) = state.gamma;
lg.v(k) = drv.v;        lg.phase(k) = drv.phase;
lg.rear_gap(k) = g.rear_gap;   lg.lat_gap(k) = g.lat_gap;
lg.align_offset(k) = g.align_offset;
lg.lat_gap_rng(k, :) = g.lat_gap_rng;

lg.flt(k, :) = fault_inject('truth', fs, t);     % scoring only
if ~sl.on, return; end
rd = ranger_model(g, bay, p, run.sr);
[rd, fs] = fault_inject('rng', fs, rd, t, p);
lg.rng_rx(k, :) = rd.rx;
lg.rng_range(k, :) = rd.range;
lg.rng_valid(k, :) = rd.valid;
lg.rng_amp(k, :) = rd.amp;
lg.rng_status(k, :) = rd.status;
m = p.sim.lid_every;                          % 10 steps per scan
if p.sens.lid_perfect
    % Step 3: snapshot of the current pose on every 10th step.
    if mod(k - 1, m) == 0
        sc = lidar_model(g, bay, p);
        [sc, fs] = fault_inject('lid', fs, sc, t, p);
        if ~isempty(sc), sl = store_scan(sl, sc, t, k); end
    end
elseif k > m && mod(k - 1 - run.lid_phase, m) == 0
    % Step 4c: a scan delivered now was measured over the last 100 ms. Slot j
    % (10 ms each) uses the pose at its mid-time: the mean of logged rows
    % k-m+j-1 and k-m+j (straight-line motion within 10 ms).
    ns = p.lid.n_time_slots;
    for j = ns:-1:1
        a = k - m + (j - 1) * m / ns;  b = a + m / ns;
        st = struct('x', 0.5 * (lg.x(a) + lg.x(b)), 'y', 0.5 * (lg.y(a) + lg.y(b)), ...
                    'psi', 0.5 * (lg.psi(a) + lg.psi(b)));
        G(j) = container_geometry(st, run.L, p);
    end
    sc = lidar_model(G, bay, p, run.sr);
    [sc, fs] = fault_inject('lid', fs, sc, t, p);       % sc = [] when no scan arrives
    if ~isempty(sc), sl = store_scan(sl, sc, t, k); end
end
end


function sl = store_scan(sl, sc, t, k)
% Append one scan to the store (t = delivery time).
sl.n = sl.n + 1;
sl.t(sl.n) = t;  sl.k(sl.n) = k;
sl.range(sl.n, :) = single(sc.range);
sl.t_offset = sc.t_offset;   % changes < 0.04 ms with the grid offset: one copy kept
sl.ang_off(sl.n) = sc.ang_off;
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
if ~sl.on, sc = []; return; end
sc = struct('t', sl.t(1:sl.n), 'k', sl.k(1:sl.n), ...
            'angle', sl.angle, 'range', sl.range(1:sl.n, :), 't_offset', sl.t_offset, 'ang_off', sl.ang_off(1:sl.n));
end


function reason = end_reason(lg, k, drv, final, p)
% Run ends on contact (rear or side, step 6), standstill after the final stop (final = true; in
% closed loop only once a rear stop / degraded, or under 'halt' any stop, has
% been sent), or the time guard.
reason = '';
if lg.rear_gap(k) <= p.score.contact_gap
    reason = 'contact';
elseif lg.lat_gap(k) <= p.score.contact_gap
    reason = 'contact';                          % side touches the wall (step 6)
elseif final && drv.v <= 0 && drv.v_cmd <= 0
    reason = 'stopped';
elseif lg.t(k) >= p.sim.t_max - 0.5 * p.sim.dt
    reason = 'timeout';
end
end


function [mon, lg, sl] = monitor_at(mon, lg, sl, k, p)
% Closed loop: run the monitor on this step's sensor readings only (the
% ranger frame just logged and the scan delivered at this step, if any).
scan = [];
if sl.n > 0 && sl.k(sl.n) == k
    scan = struct('range', sl.range(sl.n, :), 'angle', sl.angle + sl.ang_off(sl.n), ...
                  't_offset', sl.t_offset);
end
[mon, st] = monitor_step(mon, lg.t(k), lg.rng_range(k, :), lg.rng_valid(k, :), scan, p, lg.rng_rx(k, :));
if isfield(st, 'flt')                                % step 9b: fault state shown (log only)
    lg.excl(k, :) = st.flt.excl;  lg.unisol(k) = st.flt.unisol;
end
lg.lamp(k) = st.wo.lamp;
lg.w_rng_c(k, :) = st.wo.rng_on(1, :);  lg.w_rng_s(k, :) = st.wo.rng_on(2, :);
if ~isempty(st.est)
    e = st.est;  i = sl.n;
    sl.est.lid_ok(i) = e.lid_ok;  sl.est.rear_gap(i) = e.rear_gap;
    sl.est.corner_gap(i) = e.corner_gap;  sl.est.t_meas(i) = e.t_meas;
end
end


function [name, lf, elog] = lamp_event(lg, k, lf, elog, p)
% Closed loop: driver event from the lamp shown at this step (lamp_to_event).
[name, lf] = lamp_to_event(lg.lamp(k), lf, p);
if ~isempty(name)
    elog(end+1) = struct('type', name, 't', lg.t(k), 'x', lg.x(k), ...
                         'y', lg.y(k), 'rear_gap', lg.rear_gap(k));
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
