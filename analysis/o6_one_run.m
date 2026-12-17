function [row, out] = o6_one_run(p, i, dr)
% o6_one_run  Run i of the O6 main Monte Carlo (step 8): one fault-free
%   docking in normal bay geometry, closed loop, D16 'correct' rule, rear
%   caution 4.0 m, realistic sensors. Inputs: p (realistic flags set), i,
%   dr (optional: the draws; default o6_draw(p, i). Part B passes its own).
%   Outputs: row = one flat results struct (draws, score_run results per
%   Guide §6 / D18, dock outcome, R3 errors; with p.flt.layers_on, step 9c,
%   the fault state: n_excl sensors excluded, unisol, flt_first = first
%   excluded sensor (1-4 ranger, 5 LiDAR, 0 none), flt_layer, t_flt [s],
%   su_deg = degraded with no exclusion (start-up rule, A58)); out =
%   simulate_run output.
if nargin < 3 || isempty(dr), dr = o6_draw(p, i); end
pr = dr.pd;
run = s5d_run(pr, dr.psi, dr.gamma, dr.L, dr.phase, dr.y0);
run.v0 = dr.v0;  run.sr = dr.sr;
t0 = tic;
out = simulate_run(pr, run);
s = score_run(out, pr);
e = o6_errors(out, pr);
LP = p.lamp;  lamp = out.log.lamp;
k1 = find(lamp ~= LP.OFF, 1);                  % first lit step (A33)
el = out.event_log;  ic = find(strcmp({el.type}, 'caution'), 1);
t_first = NaN;  if ~isempty(k1), t_first = out.log.t(k1); end
t_caut = NaN;   if ~isempty(ic), t_caut = el(ic).t; end
il = find(strcmp({el.type}, 'lat_stop'), 1);
ls_rear = NaN;  if ~isempty(il), ls_rear = el(il).rear_gap; end   % rear gap at the lateral stop (D16)
fx = struct('n_excl', 0, 'unisol', 0, 'flt_first', 0, 'flt_layer', 0, 't_flt', NaN, 'su_deg', 0);
if ~isempty(out.flt)
    Fo = out.flt;  tt = [Fo.t_conf, Fo.t_unisol];  [tf, jf] = min(tt);
    fx.n_excl = sum(Fo.excl);  fx.unisol = double(Fo.unisol);
    if isfinite(tf)
        fx.t_flt = tf;
        if jf <= 5, fx.flt_first = jf;  fx.flt_layer = Fo.layer(jf); else, fx.flt_layer = Fo.layer_unisol; end
    end
    fx.su_deg = double(any(lamp == LP.DEGRADED) && ~any(Fo.excl) && ~Fo.unisol);
end
row = struct('i', i, 'seed', dr.seed, 'L', dr.L, 'psi_deg', rad2deg(dr.psi), 'gamma_deg', rad2deg(dr.gamma), ...
    'f0', out.f0, 'v0_kmh', 3.6 * dr.v0, 'y0', dr.y0, 'phase', dr.phase, 'paint', dr.sr.paint_refl, ...
    'reaction', dr.drv.reaction, 'brake_lag', dr.drv.brake_lag, 'decel', dr.drv.decel, ...
    'contact', s.contact, 'false', s.false, 'missed', s.missed, 'false_strict', s.false_strict, ...
    'missed_strict', s.missed_strict, 'false_events', s.false_events, 'missed_events', s.missed_events, ...
    'grey', s.grey, 'lat_fail', s.lat_fail, 'fail', s.fail, 'chatter', s.chatter, ...
    'lm_lat_caution', s.lat_meas(1), 'lm_rear_caution', s.lat_meas(2), 'lm_lat_stop', s.lat_meas(3), ...
    'lm_rear_stop', s.lat_meas(4), 'max_lat_meas', s.max_lat_meas, 'max_lat_true', s.max_lat_true, ...
    'max_overshoot', s.max_overshoot, 'final_rear', s.final_rear, 'final_lat', s.final_lat, ...
    'min_rear', s.min_rear, 'min_lat', s.min_lat, 'overhang', out.overhang, 'off_target', s.off_target, ...
    'n_corr', s.n_corr, 'ls_rear', ls_rear, 'crawl_all', double(~isnan(t_caut) && t_caut <= t_first + 0.05), ...
    'degraded', double(any(lamp == LP.DEGRADED)), ...
    'dark_late', double(~isempty(k1) && any(lamp(k1:end) == LP.OFF)), ...
    'n_excl', fx.n_excl, 'unisol', fx.unisol, 'flt_first', fx.flt_first, 'flt_layer', fx.flt_layer, ...
    't_flt', fx.t_flt, 'su_deg', fx.su_deg, ...
    'err_rear', e.rear, 'err_corner', e.corner, 'err_rng', e.rng, 'err_n_over', e.n_over, 'err_n', e.n, ...
    'sim_s', out.log.t(end), 'reason', out.reason, 'cpu_s', toc(t0));
end
