function [ls, done, sc, dbg] = lidar_scanner(mode, p, varargin)
% lidar_scanner  Rotating RPLIDAR S3 scan built up over the engine steps.
%   ls = lidar_scanner('init', p, sr)
%   [ls, done, sc, dbg] = lidar_scanner('step', p, ls, g, bay, t)
%   The rotor angle is phi(t) = theta0 + 2*pi*t/T_scan (T_scan and theta0 from
%   sr: 10 Hz +/- 10 % and a random phase). Samples come at a fixed rate
%   (p.lid.sample_rate = 32,000/s), so a scan has fs*T_scan points. Angle 0 (+x)
%   is the device's scan start. Each step casts only the samples taken in
%   (t - dt, t], against the container pose of that step (zero-order hold,
%   <= 1.1 cm of motion at 4 km/h). When the rotor passes angle 0 the finished
%   scan is returned (done = true) with t_stamp = the time of the wrap. The
%   first, partial scan of a run is dropped.
%   sc: angle, range, valid, amp, t (per point), t_stamp, n_pts, n_valid, xy.
%   dbg: r_true, is_cont (verification only).

switch mode
    case 'init'
        ls = init_scanner(p, varargin{1});
        done = false;  sc = [];  dbg = [];
    case 'step'
        [ls, done, sc, dbg] = step_scanner(p, varargin{:});
    otherwise
        error('lidar_scanner: unknown mode %s', mode);
end
end


function ls = init_scanner(p, sr)
ls.sr = sr;
ls.fs = p.lid.sample_rate;
ls.T = sr.lid_period;
ls.theta0 = mod(sr.lid_theta0, 2 * pi);
ls.j_next = 0;                       % next sample index to take
ls.w_cur = 0;                        % revolution number of the scan being filled
ls.partial = ls.theta0 > 0;          % the first scan started mid-revolution
ls.buf = empty_buf();
end


function b = empty_buf()
% valid / is_cont start as logical so the appended masks stay logical
% ([] is double, and [double, logical] gives double 0/1 = bad indices).
b = struct('angle', [], 'range', [], 'valid', false(1, 0), 'amp', [], 't', [], ...
           'r_true', [], 'is_cont', false(1, 0));
end


function [ls, done, sc, dbg] = step_scanner(p, ls, g, bay, t)
done = false;  sc = [];  dbg = [];
j_hi = round(t * ls.fs);
js = ls.j_next:j_hi;
if isempty(js), return; end
ls.j_next = j_hi + 1;

phi = ls.theta0 + 2 * pi * js / (ls.fs * ls.T);
w = floor(phi / (2 * pi));
a = phi - 2 * pi * w;
[s, d] = lidar_model(g, bay, p, ls.sr, a);
tj = js / ls.fs;

old = w == ls.w_cur;
ls.buf = append_buf(ls.buf, s, d, tj, old);
if all(old), return; end

% The rotor passed angle 0 during this step: the scan being filled is complete.
t_wrap = ((ls.w_cur + 1) * 2 * pi - ls.theta0) / (2 * pi) * ls.T;
if ~ls.partial
    [sc, dbg] = finish_scan(ls.buf, t_wrap, bay);
    done = true;
end
ls.partial = false;
ls.w_cur = ls.w_cur + 1;
ls.buf = append_buf(empty_buf(), s, d, tj, ~old);
end


function b = append_buf(b, s, d, tj, m)
b.angle   = [b.angle,   s.angle(m)];
b.range   = [b.range,   s.range(m)];
b.valid   = [b.valid,   s.valid(m)];
b.amp     = [b.amp,     s.amp(m)];
b.t       = [b.t,       tj(m)];
b.r_true  = [b.r_true,  d.r_true(m)];
b.is_cont = [b.is_cont, d.is_cont(m)];
end


function [sc, dbg] = finish_scan(b, t_wrap, bay)
v = logical(b.valid);
sc.angle = b.angle;  sc.range = b.range;  sc.valid = v;  sc.amp = b.amp;
sc.t = b.t;  sc.t_stamp = t_wrap;
sc.n_pts = numel(b.angle);  sc.n_valid = nnz(v);
o = [bay.lid_x, bay.lid_y];
sc.xy = o + reshape(b.range(v), [], 1) .* [reshape(cos(b.angle(v)), [], 1), ...
                                           reshape(sin(b.angle(v)), [], 1)];
dbg.r_true = b.r_true;  dbg.is_cont = logical(b.is_cont);
end
