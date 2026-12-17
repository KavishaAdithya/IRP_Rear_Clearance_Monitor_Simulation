function d = o2_ol_distance(p, v, ev)
% o2_ol_distance  Open-loop distance for the O2 hand checks (step 7a, part A).
%   No sensors; the CA2 0.5 s system allowance applies (driver_model default).
%   A scripted event at t = 0 from speed v [m/s]:
%   ev 'stop'   : distance to standstill = CA2 d_truck (§6.1)
%   ev 'caution': distance to the first logged step at or below crawl speed
%                 = CA2 d_slow (§6.3), to within one 10 ms step at crawl
run = struct('x0', p.veh.farthest_corner_x, 'y0', 5, 'psi', 0, 'gamma', 0, 'v0', v, ...
             'L', p.veh.container_len_20ft, 'events', struct('type', ev, 'trigger', 't', 'value', 0));
if strcmp(ev, 'caution')
    run.events(2) = struct('type', 'stop', 'trigger', 't', 'value', 30);   % ends the run later
end
out = simulate_run(p, run);
lg = out.log;
if strcmp(ev, 'stop')
    d = lg.x(1) - lg.x(end);
else
    k = find(lg.v <= p.drv.crawl_speed + 1e-9, 1);
    d = lg.x(1) - lg.x(k);
end
end
