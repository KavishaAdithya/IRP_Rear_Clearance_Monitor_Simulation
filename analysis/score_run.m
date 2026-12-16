function s = score_run(out, p, E)
% score_run  Score one docking manoeuvre (step 6, Guide §6). Reads the run log
%   only, so scoring never changes the simulation.
%   Inputs: out from simulate_run; p; E (optional) = the monitor's own
%   readings, as monitor_replay returns them. Default: out.mon (closed loop),
%   else monitor_replay(out, p).
%   Four warnings, in this order everywhere: [lat caution, rear caution,
%   lat stop, rear stop]. Truth: lateral = the closest point of the container
%   to the wall (lg.lat_gap), rear = lg.rear_gap (Guide §6 ground truth).
%
%   Rules (Guide §6, Guide §9 decisions 2 and 3):
%   - false  : a warning is SHOWN (its own lamp state) while the true gap is
%              more than threshold + 15 cm (R3)
%   - missed : the true gap is below threshold - 15 cm, at least 0.5 s after
%              the true crossing, and the lamp does not cover the warning
%              (lamp_covers: a stop covers the cautions; degraded covers all)
%   - grey   : a warning shown, or absent, with the true gap within 15 cm of
%              the threshold: a PASS, counted (episodes) and reported
%   - strict : false / missed with the 15 cm band removed (reported)
%   - contact: the true rear OR lateral gap reaches 0: always a failure
%   - latency (R1, R2, as worded in CA2: "when the MEASURED gap falls
%              below"): from the measured crossing to the first step the lamp
%              covers the warning, must be <= 0.5 s; checked separately, not
%              absorbed into the grey band. Measured crossing = the earliest of
%              (a) the sample time of the first of the 2 LiDAR scans in a row
%              below the threshold (the pair that confirms, §6.9), and
%              (b) for lateral warnings, the first step a ranger's N = 4
%              filtered reading is below the threshold. No measured crossing
%              = nothing to time. A crossing in the last 0.5 s of the run with
%              no lamp yet is not judged. The latency from the TRUE crossing
%              and the true gap past the line when the lamp comes on
%              (overshoot; only if the true gap crossed during the run) are
%              reported.
%   - each failure type counts once per manoeuvre, however many times
%   - chatter: the lamp returns to a state it left less than 1 s before
%
%   Output s (scalars unless noted):
%     contact, false, missed, lat_fail, fail (any of the four) : 0/1
%     false_strict, missed_strict : 0/1;  grey : grey-zone episodes
%     false_events, missed_events : episodes;  chatter : count
%     lat_meas, lat_true, overshoot : 1 x 4 [s, s, m] (NaN = no crossing)
%     max_lat_meas, max_lat_true, max_overshoot
%     final_rear, final_lat, min_lat, min_rear [m];  off_target, n_corr, reason

lg = out.log;  LP = p.lamp;  t = lg.t(:);  K = numel(t);  R3 = p.req.R3_tol;
if nargin < 3 || isempty(E)
    if isfield(out, 'mon') && ~isempty(out.mon), E = out.mon; else, E = monitor_replay(out, p); end
end
lamp = E.lamp(:);
thr  = [p.thr.lat_caution, p.thr.rear_caution, p.thr.lat_stop, p.thr.rear_stop];
tru  = [lg.lat_gap(:), lg.rear_gap(:), lg.lat_gap(:), lg.rear_gap(:)];
own  = [LP.LAT_CAUTION, LP.REAR_CAUTION, LP.LAT_STOP, LP.REAR_STOP];
C = lamp_covers(lamp, p);
rise = @(b) sum(diff([false; b(:)]) == 1);       % number of episodes in a 0/1 series

s.false_events = 0;  s.missed_events = 0;  s.grey = 0;
fs = false;  ms = false;
s.lat_meas = NaN(1, 4);  s.lat_true = NaN(1, 4);  s.overshoot = NaN(1, 4);
for j = 1:4
    shown = lamp == own(j);
    % --- false, missed, grey (truth vs lamp) ---
    s.false_events = s.false_events + rise(shown & tru(:, j) > thr(j) + R3);
    fs = fs || any(shown & tru(:, j) > thr(j));
    kc = find(tru(:, j) < thr(j) - 1e-9, 1);      % 1 nm: ignore round-off at the dock
    if isempty(kc), late = false(K, 1); else, late = t >= t(kc) + p.score.miss_allowance - 1e-9; end
    s.missed_events = s.missed_events + rise(late & ~C(:, j) & tru(:, j) < thr(j) - R3);
    ms = ms || any(late & ~C(:, j) & tru(:, j) < thr(j));
    g_on  = shown & tru(:, j) > thr(j) & tru(:, j) <= thr(j) + R3;
    g_off = late & ~C(:, j) & tru(:, j) < thr(j) & tru(:, j) >= thr(j) - R3;
    s.grey = s.grey + rise(g_on) + rise(g_off);
    % --- latency from the TRUE crossing (reported) ---
    if ~isempty(kc) && kc > 1
        km = find(C(kc:end, j), 1) + kc - 1;
        if isempty(km), s.lat_true(j) = Inf; else, s.lat_true(j) = t(km) - t(kc); end
    end
    % --- latency from the MEASURED crossing (R1, R2) ---
    tm = measured_crossing(E, j, thr(j), t);
    if ~isnan(tm)
        km = find(C(:, j) & t >= tm - 1e-9, 1);
        if ~isempty(km)
            s.lat_meas(j) = t(km) - tm;
            % Overshoot only when the true gap crossed during the run (a run
            % that starts inside a zone, D14, has no crossing to overshoot).
            if ~isempty(kc) && kc > 1, s.overshoot(j) = thr(j) - tru(km, j); end
        elseif t(end) - tm >= p.lat.warning_max
            s.lat_meas(j) = Inf;
        end
    end
end
s.contact = double(any(lg.rear_gap <= p.score.contact_gap) || any(lg.lat_gap <= p.score.contact_gap));
s.false = double(s.false_events > 0);
s.missed = double(s.missed_events > 0);
s.false_strict = double(fs);
s.missed_strict = double(ms);
s.lat_fail = double(any(s.lat_meas > p.lat.warning_max + 1e-9));
s.fail = double(s.contact || s.false || s.missed || s.lat_fail);
s.max_lat_meas = max([0, s.lat_meas(~isnan(s.lat_meas))]);
s.max_lat_true = max([0, s.lat_true(~isnan(s.lat_true))]);
s.max_overshoot = max([0, s.overshoot(~isnan(s.overshoot))]);

% --- chatter (same rule as S5b) ---
ch = find(diff(lamp) ~= 0) + 1;  s.chatter = 0;
for a = 1:numel(ch)
    prev = lamp(ch(a) - 1);
    b = find(lamp(ch(a):end) == prev, 1);
    if ~isempty(b) && (b - 1) * p.sim.dt < 1.0, s.chatter = s.chatter + 1; end
end

% --- outcome of the manoeuvre (reported) ---
s.final_rear = lg.rear_gap(end);  s.final_lat = lg.lat_gap(end);
s.min_rear = min(lg.rear_gap);    s.min_lat = min(lg.lat_gap);
s.off_target = NaN;  if isfield(out, 'off_target'), s.off_target = double(out.off_target); end
s.n_corr = 0;        if isfield(out, 'n_corr'), s.n_corr = out.n_corr; end
s.reason = '';       if isfield(out, 'reason'), s.reason = out.reason; end
end


function tm = measured_crossing(E, j, thr, t)
% Earliest time the monitor's own reading for warning j fell below thr:
% LiDAR = sample time of the first of 2 consecutive face scans below thr;
% ranger (lateral warnings only) = first step a ranger flag is on.
tm = NaN;
ok = find(E.lid_ok(:));
if j == 1 || j == 3, est = E.corner_gap(ok); else, est = E.rear_gap(ok); end
b = est(:) < thr;
i2 = find(b(1:end-1) & b(2:end), 1);
if ~isempty(i2)
    tm = E.scan_t(ok(i2)) + E.t_meas(ok(i2));
end
if j == 1, fl = any(E.w_rng_c, 2); elseif j == 3, fl = any(E.w_rng_s, 2); else, fl = []; end
if ~isempty(fl)
    kr = find(fl, 1);
    if ~isempty(kr), tm = min([tm, t(kr)]); end      % min ignores NaN
end
end
