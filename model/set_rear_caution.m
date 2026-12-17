function p = set_rear_caution(p, d)
% set_rear_caution  Move the rear caution threshold (O2 sweep, Guide §9 #5).
%   Inputs: p, d = new rear caution distance [m]. Output: p with the caution
%   and its switch-off value moved together, so the 5 cm hysteresis (§6.9)
%   is kept. warning_logic and score_run read p.thr every step, so nothing
%   else needs changing.
p.thr.rear_caution     = d;
p.thr.rear_caution_off = d + p.thr.hysteresis;
end
