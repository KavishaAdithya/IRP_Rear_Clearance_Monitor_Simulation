function [drv, ds] = driver_model(mode, p, varargin)
% driver_model  Driver speed control. Inputs: mode 'init' (p, v0) or 'step'
%   (p, drv, event) where event is '', 'caution' or 'stop'; mode 'phases' (p)
%   returns the phase codes. Outputs: driver struct drv, distance ds this step.

ds = 0;
switch mode
    case 'phases'
        drv = phase_codes();
    case 'init'
        drv = init_driver(p, varargin{1});
    case 'step'
        [drv, ds] = step_driver(p, varargin{1}, varargin{2});
    otherwise
        error('driver_model: unknown mode %s', mode);
end
end


function ph = phase_codes()
% Labels for the driver phase (codes only, not design values).
ph.APPROACH  = 1;   % moving at the approach speed
ph.ALLOWANCE = 2;   % system allowance after an event
ph.REACTION  = 3;   % driver reaction time
ph.BRAKE_LAG = 4;   % brake lag
ph.DECEL     = 5;   % braking towards the target speed
ph.CRAWL     = 6;   % holding the crawl speed
ph.STOPPED   = 7;   % standstill
ph.names = {'approach', 'allowance', 'reaction', 'brake lag', 'decel', 'crawl', 'stopped'};
end


function drv = init_driver(p, v0)
% Start at speed v0 with no pending events.
drv.v        = v0;      % current speed [m/s]
drv.v_cmd    = v0;      % speed the driver is currently aiming for
drv.pend_tgt = [];      % target speed of each event still in its response delay
drv.pend_n   = [];      % steps since each pending event
% Response delay split into steps (counting steps avoids round-off in time).
drv.n_allow = round(p.drv.system_allowance / p.sim.dt);
drv.n_react = round((p.drv.system_allowance + p.drv.reaction_time) / p.sim.dt);
drv.n_total = round((p.drv.system_allowance + p.drv.reaction_time + p.drv.brake_lag) / p.sim.dt);
drv.phase   = phase_now(drv, p);
end


function [drv, ds] = step_driver(p, drv, event)
% Add a new event, apply events whose delay is over, then move the speed.
if ~isempty(event)
    drv.pend_tgt(end+1) = event_target(event, p);
    drv.pend_n(end+1)   = 0;
end

done = drv.pend_n >= drv.n_total;          % delay finished: brakes now act
if any(done)
    drv.v_cmd = min([drv.v_cmd, drv.pend_tgt(done)]);
    drv.pend_tgt(done) = [];
    drv.pend_n(done)   = [];
end

[drv.v, ds] = speed_step(drv.v, drv.v_cmd, p);
drv.pend_n = drv.pend_n + 1;
drv.phase = phase_now(drv, p);     % phase at the end of this step
end


function v_tgt = event_target(event, p)
% Caution -> crawl speed, stop -> zero.
switch event
    case 'caution', v_tgt = p.drv.crawl_speed;
    case 'stop',    v_tgt = 0;
    otherwise, error('driver_model: unknown event %s', event);
end
end


function [v_new, ds] = speed_step(v, v_cmd, p)
% Brake at p.drv.decel until v_cmd. Distance is exact even when the target
% is reached part-way through the step.
dt = p.sim.dt;  a = p.drv.decel;
if v <= v_cmd                               % no braking needed (driver never speeds up)
    v_new = v;  ds = v * dt;
    return;
end
tau = (v - v_cmd) / a;                      % time needed to reach the target
if tau >= dt
    v_new = v - a * dt;
    ds = v * dt - 0.5 * a * dt^2;
else
    v_new = v_cmd;
    ds = v * tau - 0.5 * a * tau^2 + v_cmd * (dt - tau);
end
end


function ph = phase_now(drv, p)
% Phase for logging. A pending event (newest first) sets the phase.
c = phase_codes();
if ~isempty(drv.pend_n)
    n = drv.pend_n(end);
    if n < drv.n_allow,     ph = c.ALLOWANCE;
    elseif n < drv.n_react, ph = c.REACTION;
    else,                   ph = c.BRAKE_LAG;
    end
elseif drv.v > drv.v_cmd
    ph = c.DECEL;
elseif drv.v_cmd <= 0
    ph = c.STOPPED;
elseif drv.v_cmd <= p.drv.crawl_speed
    ph = c.CRAWL;
else
    ph = c.APPROACH;
end
end
