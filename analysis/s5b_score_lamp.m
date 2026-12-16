function s = s5b_score_lamp(out, E, p)
% Light scoring for 5b (step 6 writes the full score_run.m), Guide §6:
%   false  : a warning is SHOWN (its own lamp state) while truth > thr + 15 cm
%   missed : truth < thr - 15 cm, at least 0.5 s after the crossing, and the
%            lamp does not cover it
%   grey   : the same events with truth within +-15 cm of the threshold
%   strict : false/missed with the 15 cm band removed
%   chatter: lamp returns to a state it left less than 1 s before
lg = out.log;  LP = p.lamp;  t = lg.t;  R3 = p.req.R3_tol;
thr  = [p.thr.lat_caution, p.thr.rear_caution, p.thr.lat_stop, p.thr.rear_stop];
tru  = [lg.lat_gap, lg.rear_gap, lg.lat_gap, lg.rear_gap];
own  = [LP.LAT_CAUTION, LP.REAR_CAUTION, LP.LAT_STOP, LP.REAR_STOP];
C = lamp_covers(E.lamp, p);
s.false = 0;  s.missed = 0;  s.grey = 0;  s.false_strict = 0;  s.missed_strict = 0;  s.max_lat = 0;
for j = 1:4
    shown = E.lamp == own(j);
    s.false  = s.false  + sum(shown & tru(:, j) > thr(j) + R3);
    s.false_strict = s.false_strict + sum(shown & tru(:, j) > thr(j));
    kc = find(tru(:, j) < thr(j) - 1e-9, 1);      % 1 nm: ignore round-off at the dock
    if isempty(kc), late = false(size(t)); else, late = t >= t(kc) + p.lat.warning_max; end
    s.missed = s.missed + sum(late & ~C(:, j) & tru(:, j) < thr(j) - R3);
    s.missed_strict = s.missed_strict + sum(late & ~C(:, j) & tru(:, j) < thr(j));
    s.grey = s.grey + sum(shown & tru(:, j) > thr(j) & tru(:, j) <= thr(j) + R3) ...
                    + sum(late & ~C(:, j) & tru(:, j) < thr(j) & tru(:, j) >= thr(j) - R3);
    if ~isempty(kc)
        km = find(C(:, j) & (1:numel(t))' >= kc, 1);
        if isempty(km), s.max_lat = Inf; else, s.max_lat = max(s.max_lat, t(km) - t(kc)); end
    end
end
ch = find(diff(E.lamp) ~= 0) + 1;  s.chatter = 0;
for a = 1:numel(ch)
    prev = E.lamp(ch(a) - 1);
    b = find(E.lamp(ch(a):end) == prev, 1);
    if ~isempty(b) && (b - 1) * p.sim.dt < 1.0, s.chatter = s.chatter + 1; end
end
end
