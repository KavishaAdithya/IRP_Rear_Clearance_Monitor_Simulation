function [row, out] = o2b_one_run(p, i, thr, factor)
% o2b_one_run  Run i of the O2b rear caution sweep at threshold thr (step 7b).
%   Rear-led straight truck (D19, A41) at 4 km/h (the R1 limit; Guide §3A:
%   a CA2 limit is the edge of the range), start x = 16 m, closed loop,
%   realistic sensors, drawn driver (A39, x factor). Same draws at every
%   threshold (o2b_draw). Output row: one flat struct of results; out: the
%   simulate_run output (for plotting one run).
dr = o2b_draw(p, i, factor);
pr = set_rear_caution(dr.pd, thr);
t0 = tic;
out = simulate_run(pr, o2_run(pr, 'rear', p.o2.speeds_kmh(end), dr.sr, dr.phase, dr.L));
m = o2_margins(out, pr);
s = score_run(out, pr);
row = struct('i', i, 'thr', thr, 'factor', factor, 'seed', dr.seed, 'L', dr.L, 'phase', dr.phase, ...
             'reaction', dr.drv.reaction, 'brake_lag', dr.drv.brake_lag, 'decel', dr.drv.decel, ...
             'paint', dr.sr.paint_refl, 'contact', m.contact, 'room', m.room, 'rear_crawl', m.rear_crawl, ...
             'caution_rear', m.caution.rear, 'v_line', m.v_line, 'stop_rear', m.stop.rear, 'stop_v', m.stop.v, ...
             'final_rear', m.final_rear, 'min_rear', m.min_rear, 'false', s.false, 'missed', s.missed, ...
             'grey', s.grey, 'lat_fail', s.lat_fail, 'fail', s.fail, 'max_lat_meas', s.max_lat_meas, ...
             'reason', out.reason, 'cpu_s', toc(t0));
end
