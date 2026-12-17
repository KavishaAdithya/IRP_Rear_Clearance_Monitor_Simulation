function varargout = fault_layers(mode, varargin)
% fault_layers  Step 9b: the four fault-detection layers of CA2 §7.1-7.5.
%   Sees ONLY what the monitor sees (ranger frames, frame arrival, LiDAR scan
%   ranges and the monitor's own estimates), never the truth or the injected
%   fault (Guide §4, CA4 rule 3).
%
%   F = fault_layers('init', p)
%   [F, range, valid] = fault_layers('rng', F, t, range, valid, rx, p)
%       Every 10 ms, BEFORE the N = 4 averaging. Layer 1: no frame from a
%       ranger for 50 ms (Table 16). Layer 2: a valid frame more than 17 cm
%       from the last accepted one (§7.2) is held out (valid = false); if the
%       next frame is still that far off, the fault is confirmed (§7 intro).
%       Not checked during the first 4 valid frames, nor while the ranger is
%       within 0.3 m of the container's rear end or of either possible front
%       end (rear corner from the LiDAR / EKF + 20 ft or 40 ft, A59).
%   [F, use] = fault_layers('scan', F, t, range, angle, est, rng_gap, p)
%       Every delivered LiDAR scan. Layer 1: < 1,000 valid points in 2 scans
%       in a row; reference target (building back wall, A57) off by > 6 cm in
%       3 scans. Layer 2: rear gap more than 22 cm from the last accepted
%       scan: held out (use = false), confirmed on the next. Then the EKF
%       update (Layer 4) and Layer 3 (30 cm rule + coverage check, A60).
%   F = fault_layers('step', F, t, rng_gap, got_scan, p)
%       Every 10 ms, after the averaging. Layer 1 LiDAR timeout (no scan for
%       0.2 s); EKF prediction every 0.02 s; Layer 4 ranger test (A62, A63).
%   Fault state (D22: a confirmed fault latches until the next wake):
%     F.excl     1 x 5 sensor excluded [L1-L4, LiDAR]
%     F.unisol   a disagreement no single exclusion explains (§7.3)
%     F.t_conf   1 x 5 time each sensor was excluded [s] (NaN = never)
%     F.layer    1 x 5 layer that excluded it (1-4)
%     F.t_unisol, F.layer_unisol   the same for the unisolated case
%     F.deg      any(F.excl) || F.unisol: show degraded (§7.5)
%   Isolation (§7.3, used by Layers 3 and 4): one ranger disagrees and
%   another ranger agrees -> that ranger; two or more rangers all disagree
%   and agree with each other within 30 cm -> the LiDAR; otherwise the fault
%   is not isolated (degraded, unisol).

switch mode
    case 'init',  varargout{1} = init(varargin{:});
    case 'rng',   [varargout{1}, varargout{2}, varargout{3}] = rng_frame(varargin{:});
    case 'scan',  [varargout{1}, varargout{2}] = lid_scan(varargin{:});
    case 'step',  varargout{1} = every_step(varargin{:});
    otherwise, error('fault_layers: unknown mode %s', mode);
end
end


function F = init(p)
n = p.rng.n;
F.excl = false(1, n + 1);  F.unisol = false;  F.deg = false;
F.t_conf = NaN(1, n + 1);  F.layer = NaN(1, n + 1);
F.t_unisol = NaN;  F.layer_unisol = NaN;
% Layer 1
F.t_last_rx = zeros(1, n);          % wake = t 0
F.t_last_scan = 0;
F.n_lowpts = 0;  F.n_refoff = 0;
F.ref_x = NaN;                      % last reference reading (for the log)
% Layer 2
F.r_ref = NaN(1, n);  F.n_ok = zeros(1, n);  F.susp = false(1, n);
F.l_ref = NaN;  F.l_susp = false;
F.xr = NaN;                         % monitor's latest rear-corner x (LiDAR / EKF), for the Layer 2 band
% Layer 3
F.c3 = zeros(1, n);
% Layer 4 (EKF)
F.ekf_on = false;  F.s = zeros(5, 1);  F.P = zeros(5);
F.t_pred = 0;  F.t_upd = -Inf;
F.win = -1;  F.w_sum = zeros(1, n);  F.w_n = zeros(1, n);  F.c4 = zeros(1, n);
F.q4 = NaN(1, n);                   % last window statistic (log)
F.q4max = zeros(1, n);              % largest window statistic so far (calibration, A63)
F.ref_dev = 0;                      % largest |reference reading - ref_x| so far (A57)
F.e3max = zeros(1, n);              % largest |Layer 3 residual| beside the container (log)
F.j2max = zeros(1, n + 1);          % largest accepted jump, rangers per frame / LiDAR rear per scan (log)
end


%% ---- Rangers, before averaging: Layers 1 and 2 ----
function [F, r, v] = rng_frame(F, t, r, v, rx, p)
lim = p.flt.rng_jump_max;
for i = 1:numel(r)
    if F.excl(i), continue; end
    if rx(i), F.t_last_rx(i) = t; end
    if t - F.t_last_rx(i) >= p.flt.rng_timeout - 1e-9
        F = exclude(F, i, t, 1);  continue;             % Table 16: no frame for 50 ms
    end
    if ~v(i)                                            % no frame or no target: start again
        F.n_ok(i) = 0;  F.susp(i) = false;  continue;
    end
    near_end = ~isnan(F.xr) && at_end(p.rng.x(i) - F.xr, p);   % beam on a container end (A59)
    if ~near_end && F.n_ok(i) >= p.flt.rng_grace && abs(r(i) - F.r_ref(i)) > lim
        if F.susp(i)
            F = exclude(F, i, t, 2);                    % jump still there: confirmed
        else
            F.susp(i) = true;                           % first jump: suspect, held out
        end
        v(i) = false;  r(i) = NaN;
    else
        if ~near_end && F.n_ok(i) >= p.flt.rng_grace, F.j2max(i) = max(F.j2max(i), abs(r(i) - F.r_ref(i))); end
        F.r_ref(i) = r(i);  F.n_ok(i) = F.n_ok(i) + 1;  F.susp(i) = false;
    end
end
end


%% ---- LiDAR scan: Layers 1, 2, EKF update, Layer 3 ----
function [F, use] = lid_scan(F, t, range, angle, est, g, p)
use = true;
F.t_last_scan = t;
if F.excl(5), use = false; return; end
r = double(range(:)');  a = angle(:)';
% Layer 1: valid points (Table 16), 2 scans in a row
if sum(isfinite(r)) < p.lid.min_valid_points, F.n_lowpts = F.n_lowpts + 1; else, F.n_lowpts = 0; end
if F.n_lowpts >= p.flt.lid_points_scans, F = exclude(F, 5, t, 1); use = false; return; end
% Layer 1: reference target, the building back wall (A57), 3 scans in a row
x = p.lid.x + r .* cos(a);
sel = isfinite(r) & x < p.flt.ref_x + p.flt.ref_band;
if sum(sel) >= p.flt.ref_min_pts, F.ref_x = median(x(sel)); else, F.ref_x = NaN; end
if ~isnan(F.ref_x), F.ref_dev = max(F.ref_dev, abs(F.ref_x - p.flt.ref_x)); end
if isnan(F.ref_x) || abs(F.ref_x - p.flt.ref_x) > p.flt.ref_tol
    F.n_refoff = F.n_refoff + 1;
else
    F.n_refoff = 0;
end
if F.n_refoff >= p.flt.ref_scans, F = exclude(F, 5, t, 1); use = false; return; end
if ~est.lid_ok, return; end
% Layer 2: rear gap jump (§7.2), held out, confirmed on the next face scan
if ~isnan(F.l_ref) && abs(est.rear_gap - F.l_ref) > p.flt.lid_jump_max
    if F.l_susp, F = exclude(F, 5, t, 2); use = false; return; end
    F.l_susp = true;  use = false;  return;
end
if ~isnan(F.l_ref), F.j2max(5) = max(F.j2max(5), abs(est.rear_gap - F.l_ref)); end
F.l_ref = est.rear_gap;  F.l_susp = false;  F.xr = est.x_r;
% Layer 4: EKF update from this scan
F = ekf_update(F, t, est, p);
% Layer 3: 30 cm rule on 2 scans in a row (§7.3) + coverage (A60, D22)
n = numel(g);  dis = false(1, n);  cmp = false(1, n);  cov = false(1, n);  e = NaN(1, n);
for i = 1:n
    if F.excl(i) || isnan(g(i)), F.c3(i) = 0; continue; end
    dx = p.rng.x(i) - est.x_r;
    e(i) = g(i) - (est.corner_gap + dx * tan(est.psi));
    if dx > p.flt.cross_skip && ~at_end(dx, p)           % beside the side, off both ends (A60)
        cmp(i) = true;  dis(i) = abs(e(i)) > p.flt.cross_max;
        F.e3max(i) = max(F.e3max(i), abs(e(i)));
    elseif dx < -p.flt.cross_skip
        cmp(i) = true;  dis(i) = true;  cov(i) = true;   % sees a container where none can be
    end
    if dis(i), F.c3(i) = F.c3(i) + 1; else, F.c3(i) = 0; end
end
D = find(F.c3 >= p.flt.cross_consec);
if isempty(D), return; end
% Coverage disagreements: a reading on the extended side line means the
% LiDAR rear is wrong; otherwise the ranger is (A60).
Dc = D(cov(D));
for i = Dc
    if abs(e(i)) <= p.flt.cross_max, F = exclude(F, 5, t, 3); return; end
    F = exclude(F, i, t, 3);
end
F = isolate(F, setdiff(D, Dc), find(cmp & ~dis), e, t, 3, p);
end


%% ---- Every step: LiDAR timeout, EKF prediction, Layer 4 ----
function F = every_step(F, t, g, got_scan, p) %#ok<INUSD>
if ~F.excl(5) && t - F.t_last_scan >= p.flt.lid_timeout - 1e-9
    F = exclude(F, 5, t, 1);                            % Table 16: no scan for 0.2 s
end
if ~F.ekf_on, return; end
if F.excl(5) || t - F.t_upd > p.flt.lid_timeout + 1e-9
    F.ekf_on = false;  F.c4(:) = 0;  return;           % no fresh LiDAR: nothing to test against
end
while F.t_pred + p.flt.ekf_dt <= t + 1e-9               % EKF prediction every 0.02 s
    F = ekf_predict(F, p.flt.ekf_dt, p);
    F.t_pred = F.t_pred + p.flt.ekf_dt;
end
F.xr = F.s(1);                                          % rear corner now, between scans
% Layer 4: ranger residual against the EKF prediction, 0.1 s windows
s = F.s;  n = numel(g);
w = floor(t / p.flt.ekf_win + 1e-9);
if w ~= F.win
    if F.win >= 0, F = window_end(F, t, p); end
    F.win = w;  F.w_sum(:) = 0;  F.w_n(:) = 0;
end
for i = 1:n
    if F.excl(i) || isnan(g(i)), continue; end
    dx = p.rng.x(i) - s(1);
    if dx <= p.flt.cross_skip || at_end(dx, p), continue; end
    F.w_sum(i) = F.w_sum(i) + g(i) - (s(3) + dx * tan(s(4)));
    F.w_n(i) = F.w_n(i) + 1;
end
end


function F = window_end(F, t, p)
% Close a 0.1 s window: q = mean^2 / (H P H' + sig_w^2), A62; 2 windows over
% the limit in a row = disagreement, then isolate (§7.3 rules).
s = F.s;  n = numel(F.w_n);  bad = false(1, n);  ok = false(1, n);  d = NaN(1, n);
F.q4(:) = NaN;
for i = 1:n
    if F.excl(i) || F.w_n(i) < p.flt.ekf_win / p.sim.dt / 2, F.c4(i) = 0; continue; end
    dx = p.rng.x(i) - s(1);
    H = [-tan(s(4)), 0, 1, dx / cos(s(4))^2, 0];
    d(i) = F.w_sum(i) / F.w_n(i);
    F.q4(i) = d(i)^2 / (H * F.P * H' + p.flt.ekf_sig_w^2);
    F.q4max(i) = max(F.q4max(i), F.q4(i));
    if F.q4(i) > p.flt.ekf_nis_max, F.c4(i) = F.c4(i) + 1; bad(i) = true; else, F.c4(i) = 0; ok(i) = true; end
end
D = find(F.c4 >= 2);
if ~isempty(D), F = isolate(F, D, find(ok), d, t, 4, p); end
end


function F = isolate(F, D, A, e, t, L, p)
% §7.3: D = rangers that disagree (confirmed), A = rangers checked that agree.
if isempty(D), return; end
if ~isempty(A)
    for i = D, F = exclude(F, i, t, L); end            % others agree: the ranger(s)
elseif numel(D) >= 2 && max(e(D)) - min(e(D)) <= p.flt.cross_max
    F = exclude(F, 5, t, L);                           % rangers agree with each other: the LiDAR
elseif ~F.unisol
    F.unisol = true;  F.t_unisol = t;  F.layer_unisol = L;  F.deg = true;
end
end


function e = at_end(dx, p)
% True if a ranger dx metres past the monitor's rear corner (towards the
% front) is within cross_skip of the rear end or of either possible front
% end (20 ft or 40 ft container, the only lengths, CA2 App. C): there the
% beam slides along an end face and the healthy reading changes fast (A59).
e = any(abs(dx - [0, p.veh.container_lengths]) < p.flt.cross_skip);
end


function F = exclude(F, j, t, L)
% Confirm a fault on sensor j (1-4 ranger, 5 LiDAR); latches (D22).
if F.excl(j), return; end
F.excl(j) = true;  F.t_conf(j) = t;  F.layer(j) = L;  F.deg = true;
if j == 5, F.ekf_on = false; end
end


%% ---- EKF (Layer 4, CA2 §7.4), state [x_r, v, a, psi, f] ----
function F = ekf_update(F, t, est, p)
z = [est.x_r; est.corner_gap; est.psi];
R = diag([p.flt.ekf_r_x, p.flt.ekf_r_a, p.flt.ekf_r_psi] .^ 2);
H = [1 0 0 0 0; 0 0 1 0 0; 0 0 0 1 0];
if ~F.ekf_on
    F.s = [z(1); 0; z(2); z(3); 0];
    F.P = diag([p.flt.ekf_r_x^2, p.drv.approach_speed^2, p.flt.ekf_r_a^2, p.flt.ekf_r_psi^2, 0.125^2]);
    F.ekf_on = true;  F.t_pred = t;  F.t_upd = t;  F.c4(:) = 0;  F.win = -1;
    return;
end
y = z - H * F.s;
S = H * F.P * H' + R;
K = F.P * H' / S;
F.s = F.s + K * y;
F.P = (eye(5) - K * H) * F.P;
F.t_upd = t;
end


function F = ekf_predict(F, dt, p)
s = F.s;  v = s(2);  f = s(5);
s(1) = s(1) - v * dt;
s(3) = s(3) - f * v * dt;
A = eye(5);
A(1, 2) = -dt;  A(3, 2) = -f * dt;  A(3, 5) = -v * dt;
% Random walk sized so that over one LiDAR scan period (0.1 s) each state can
% change by its largest real rate x 0.1 s (A61): var per step = q^2 T dt.
T = 1 / p.lid.rate;
Q = diag([0, p.flt.ekf_q_acc^2, 0, p.flt.ekf_q_psi^2, p.flt.ekf_q_f^2]) * dt * T;
F.s = s;
F.P = A * F.P * A' + Q;
end
