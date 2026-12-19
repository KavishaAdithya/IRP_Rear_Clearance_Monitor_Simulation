function [row, out, H] = o7_one_run(p, set, group, j)
% o7_one_run  Step 9d (O7): one fault run, separate from the Monte Carlo (D21).
%   Inputs: p (realistic sensors, fault layers on), set (1 main, 2 bias
%   sweep, 3 present at wake), group (type index in p.flt.fault_types, or
%   bias-size index), j (run number). Outputs: row (flat results struct, A67),
%   out (the fault run), H (the healthy run of the same seed).
%   Steps:
%     1. Seeds (o7_seed). The fault (sensor, size, onset fraction) is drawn
%        from its own seed; the run itself is an O6-style docking (o6_draw
%        ranges) from the run seed, so its noise does not depend on the fault.
%     2. Healthy run, same seed, fault layers on, 2 s hold at the end (A66).
%     3. Onset (D21, A66): uniform over the steps where every faulty sensor
%        sees the container in the healthy run (ranger: valid reading; LiDAR:
%        rear face found), ending 1 s (drift: + time to reach 10 cm) before
%        the healthy run ends. Wake set: onset 0.
%     4. Fault run, same seed. 5. Scoring (A67), from the monitor's own fault
%        log and the lamp; the truth is used only to score.
[s_run, s_flt] = o7_seed(p, set, group, j);
types = p.flt.fault_types;
if set == 2, type = 'bias'; else, type = types{group}; end

% 1. Fault draw, own seed
rng(s_flt, 'twister');
faults = fault_draw(p, type);
if set == 2
    faults.b = sign(faults.b) * p.o7.bias_sizes(group);    % fixed size, sign as drawn (A64)
end
u_on = rand;
spare = cell(1, 10);                                       % spare pairs for simultaneous (A66)
for k = 1:10, spare{k} = fault_draw(p, type); end

% 2. Healthy run, same seed (o6_draw with this run's seed)
pr = p;  pr.o6.seed_offset = s_run - p.runs.seed_base - 1;
dr = o6_draw(pr, 1);
H = do_run(dr, [], p);

% 3. Onset
unseen = 0;
if set == 3
    t_on = 0;
else
    [ok, t_on] = pick_onset(H, faults, u_on, p);
    k = 0;
    while ~ok && strcmp(type, 'simultaneous') && k < 10
        k = k + 1;  faults = spare{k};
        [ok, t_on] = pick_onset(H, faults, u_on, p);
    end
    if ~ok
        unseen = 1;  t_on = round(u_on * max(H.log.t(end) - p.o7.onset_margin, 0) / p.sim.dt) * p.sim.dt;
    end
end
for k = 1:numel(faults), faults(k).t_on = t_on; end

% 4. Fault run, same seed
dr = o6_draw(pr, 1);
out = do_run(dr, faults, p);

% 5. Scoring (A67)
LP = p.lamp;  L = out.log;  F = out.flt;  t = L.t;
fs = unique([faults.sensor]);
t_ref = t_on;
if strcmp(type, 'drift'), t_ref = t_on + p.flt.bias_min_detect / abs(faults.rate); end
if set == 3                                   % present at wake: timed from when the faulty
    ks = find(seen_steps(H, faults, p), 1);   % sensor first sees the container (healthy run)
    if ~isempty(ks), t_ref = H.log.t(ks); end
end
tc = F.t_conf;  ex = find(F.excl & tc >= t_on - 1e-9);           % excluded after onset
pre = sum(F.excl & tc < t_on - 1e-9);                             % excluded before onset (false)
tu = F.t_unisol;  uni = F.unisol && tu >= t_on - 1e-9;
tdet = min([tc(ex), tu(uni)]);
det = ~isempty(tdet);
kd = find(L.lamp == LP.DEGRADED & t >= t_on - 1e-9, 1);
t_ind = NaN;  clr = 0;  masked = 0;
if ~isempty(kd)
    t_ind = t(kd) - t_ref;
    clr = double(any(L.lamp(kd:end) == LP.CLEAR));
end
if det
    kt = find(t >= tdet - 1e-9, 1);
    % Detected, but degraded not shown because the rear stop (red 2 Hz) is
    % already on: D17 puts the rear stop above degraded; the driver is
    % already told to stop. Reported separately (A67). Under D24 (degraded
    % above rear stop) this cannot happen: masked stays 0.
    masked = double(isempty(kd) && all(L.lamp(kt:end) == LP.REAR_STOP));
end
s = score_run(out, p);
sz = 0;
switch type
    case 'bias',       sz = faults.b;
    case 'drift',      sz = faults.rate;
    case 'loss',       sz = faults.dur;
    case 'point_loss', sz = faults.frac;
end
t_det = NaN;  if det, t_det = tdet - t_ref; end
if set == 3                                   % wake: caught before the sensor first sees the
    % container = caught before it mattered (0). Keep NaN (never detected /
    % never shown): max(0, NaN) is 0 in MATLAB and Octave (step 9e fix).
    if ~isnan(t_det), t_det = max(0, t_det); end
    if ~isnan(t_ind), t_ind = max(0, t_ind); end
end
row = struct('set', set, 'group', group, 'j', j, 'seed', s_run, 'type', type, ...
    'sensors', sum(fs .* 10 .^ (numel(fs) - 1:-1:0)), 'n_faulty', numel(fs), 'size', sz, ...
    't_on', t_on, 't_ref', t_ref, 'onset_unseen', unseen, ...
    'detected', double(det), 't_detect', t_det, ...
    'isolated', double(det && isequal(ex(:)', fs(:)') && ~uni), 'unisol', double(uni), ...
    'wrong_excl', sum(~ismember(ex, fs)), 'pre_false', pre, ...
    'indicated', double(~isnan(t_ind)), 't_indicate', t_ind, 'masked', masked, ...
    'clear_after_deg', clr, 'contact', s.contact, 'missed', s.missed, 'false', s.false, ...
    'min_rear', s.min_rear, 'min_lat', s.min_lat, 'final_rear', s.final_rear, ...
    'h_final_rear', H.log.rear_gap(end), 'reason', out.reason, 'sim_s', t(end), ...
    'L', dr.L, 'f0', out.f0, 'v0_kmh', 3.6 * dr.v0);
end


function o = do_run(dr, faults, p)
% One closed-loop O6-style docking with the given faults and the A66 hold.
run = s5d_run(dr.pd, dr.psi, dr.gamma, dr.L, dr.phase, dr.y0);
run.v0 = dr.v0;  run.sr = dr.sr;  run.fault = faults;  run.t_hold = p.o7.t_hold;
o = simulate_run(dr.pd, run);
end


function [ok, t_on] = pick_onset(H, faults, u, p)
% Onset uniform over the steps where every faulty sensor sees the container
% in the healthy run, ending onset_margin (+ drift time to 10 cm) before its end.
L = H.log;
seen = seen_steps(H, faults, p);
marg = p.o7.onset_margin;
for f = faults
    if strcmp(f.type, 'drift'), marg = max(marg, p.o7.onset_margin + p.flt.bias_min_detect / abs(f.rate)); end
end
seen = seen & L.t(:) <= L.t(end) - marg + 1e-9;
ks = find(seen);
ok = ~isempty(ks);
t_on = NaN;
if ok, t_on = L.t(ks(max(1, ceil(u * numel(ks))))); end
end


function seen = seen_steps(H, faults, p)
% Steps where every faulty sensor sees the container in the healthy run H
% (ranger: valid reading; LiDAR: rear face found by the last scan).
L = H.log;  K = numel(L.t);  seen = true(K, 1);
for f = faults
    if f.sensor <= p.rng.n
        seen = seen & L.rng_valid(:, f.sensor);
    else
        sl = false(K, 1);  M = H.mon;
        for m = 1:numel(M.scan_k)
            if M.lid_ok(m)
                k2 = K;  if m < numel(M.scan_k), k2 = M.scan_k(m + 1) - 1; end
                sl(M.scan_k(m):k2) = true;
            end
        end
        seen = seen & sl;
    end
end
end


function v = ifelse(c, a, b)
if c, v = a; else, v = b; end
end
