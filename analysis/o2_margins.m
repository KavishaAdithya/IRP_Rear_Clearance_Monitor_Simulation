function m = o2_margins(out, p)
% o2_margins  Margin read-out of one closed-loop run for O2 (step 7). Reads
%   the TRUE log only (after the run), so the monitor never sees the truth.
%   Output m (NaN where the event did not happen):
%     caution, lat_stop, stop : struct with t, rear, lat, v at the step the
%                    driver got that lamp event (out.event_log)
%     rear_crawl   : true rear gap at the first step at or below crawl speed
%                    after the caution (where slowing ends)
%     room         : rear_crawl - rear stop threshold: the caution-to-crawl
%                    margin of CA2 §6.3 (> 0: crawl reached before the line)
%     v_line       : speed when the true rear gap first reaches the rear stop
%                    threshold (crawl or below = R1.2 met at the line)
%     final_rear, final_lat, min_rear, min_lat [m];  contact 0/1;  reason
lg = out.log;  el = out.event_log;
m.caution  = event_at(el, 'caution', lg, p);
m.lat_stop = event_at(el, 'lat_stop', lg, p);
m.stop     = event_at(el, 'stop', lg, p);

m.rear_crawl = NaN;  m.room = NaN;
if ~isnan(m.caution.t)
    k0 = k_of(m.caution.t, p);
    kc = find(lg.v(k0:end) <= p.drv.crawl_speed + 1e-9, 1) + k0 - 1;
    if ~isempty(kc)
        m.rear_crawl = lg.rear_gap(kc);
        m.room = m.rear_crawl - p.thr.rear_stop;
    end
end
kl = find(lg.rear_gap <= p.thr.rear_stop, 1);
if isempty(kl), m.v_line = NaN; else, m.v_line = lg.v(kl); end
m.final_rear = lg.rear_gap(end);  m.final_lat = lg.lat_gap(end);
m.min_rear = min(lg.rear_gap);    m.min_lat = min(lg.lat_gap);
m.contact = double(out.contact);  m.reason = out.reason;
end


function e = event_at(el, ty, lg, p)
% True state at the step the driver got the first event of type ty.
e = struct('t', NaN, 'rear', NaN, 'lat', NaN, 'v', NaN);
i = find(strcmp({el.type}, ty), 1);
if isempty(i), return; end
k = k_of(el(i).t, p);
e = struct('t', el(i).t, 'rear', lg.rear_gap(k), 'lat', lg.lat_gap(k), 'v', lg.v(k));
end


function k = k_of(t, p)
% Log row of time t.
k = round(t / p.sim.dt) + 1;
end
