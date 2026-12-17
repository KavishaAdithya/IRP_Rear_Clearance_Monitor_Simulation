function varargout = fault_inject(mode, varargin)
% fault_inject  Step 9a: sensor faults between the sensor models and the
%   monitor (Guide §4, "sensor models + fault injector"; CA2 §7.6 fault types).
%   The monitor sees only what comes out of here; the fault itself (truth) is
%   logged for scoring only (CA4 rule 3).
%
%   fs = fault_inject('init', p, faults)
%       faults: struct array (fault_draw), [] or empty = no fault. Fields:
%         type    'bias' | 'stuck' | 'loss' | 'drift' | 'outliers' |
%                 'point_loss' | 'disconnect'   ('simultaneous' = 2 entries)
%         sensor  1-4 = ranger L1-L4, 5 = LiDAR
%         t_on    onset time [s] (the fault is permanent from t_on, except
%                 'loss', which lasts dur seconds)
%         b       bias [m, signed];  rate  drift rate [m/s, signed]
%         dur     loss duration [s]; prob  outlier probability per frame
%                 (ranger) or per point (LiDAR); mag [lo hi] outlier size [m]
%         frac    share of LiDAR points lost (point_loss)
%   [rd, fs] = fault_inject('rng', fs, rd, t, p)
%       One ranger frame (ranger_model output) at time t. Adds rd.rx (1 x 4):
%       false = no frame arrived (loss, disconnect). A missing frame also has
%       range NaN, valid false.
%   [sc, fs] = fault_inject('lid', fs, sc, t, p)
%       One LiDAR scan at its delivery time t. sc = [] when no scan arrives.
%   act = fault_inject('truth', fs, t)
%       1 x 5 logical: which sensor is faulty at time t (scoring only).
%
%   Before t_on nothing is changed and no random number is drawn, so a fault
%   run is identical to the healthy run of the same seed until the onset.
%   Readings stay on the sensor output grid (1 cm, ranger and LiDAR) and
%   inside the sensor's output window (ranger clamps at 0.2 m, D3; a LiDAR
%   point below its 5 cm minimum is dropped).
%   Sizes and rates are assumptions A50-A56 (CA2 gives only the 10 cm bias).

switch mode
    case 'init'
        p = varargin{1};  faults = varargin{2};
        if isempty(faults), faults = struct('type', {}, 'sensor', {}, 't_on', {}); end
        fs.f = faults;
        fs.last_rng = NaN(4, 4);              % per ranger: [range valid amp status] last frame before onset
        fs.last_lid = [];                     % last scan before onset (stuck)
        fs.n_rng = p.rng.n;
        varargout = {fs};
    case 'rng'
        [fs, rd, t, p] = deal(varargin{:});
        rd.rx = true(1, fs.n_rng);
        if isempty(fs.f), varargout = {rd, fs}; return; end      % healthy run: untouched
        for s = 1:fs.n_rng
            j = find([fs.f.sensor] == s, 1);
            if isempty(j) || t < fs.f(j).t_on - 1e-9
                fs.last_rng(s, :) = [rd.range(s), rd.valid(s), rd.amp(s), rd.status(s)];
                continue;
            end
            f = fs.f(j);  dt_on = t - f.t_on;
            switch f.type
                case 'bias',     rd = rng_offset(rd, s, f.b, p);
                case 'drift',    rd = rng_offset(rd, s, f.rate * dt_on, p);
                case 'stuck'
                    if isnan(fs.last_rng(s, 2))           % stuck from wake: holds its first frame (A56)
                        fs.last_rng(s, :) = [rd.range(s), rd.valid(s), rd.amp(s), rd.status(s)];
                    end
                    h = fs.last_rng(s, :);
                    rd.range(s) = h(1);  rd.valid(s) = logical(h(2));  rd.amp(s) = h(3);  rd.status(s) = h(4);
                case 'outliers'
                    if rd.valid(s) && rand < f.prob
                        rd = rng_offset(rd, s, out_size(f.mag), p);
                    end
                case 'loss'
                    if dt_on < f.dur - 1e-9, rd = rng_missing(rd, s); end
                case 'disconnect', rd = rng_missing(rd, s);
                otherwise, error('fault_inject: %s does not apply to a ranger.', f.type);
            end
        end
        varargout = {rd, fs};
    case 'lid'
        [fs, sc, t, p] = deal(varargin{:});
        if isempty(fs.f), varargout = {sc, fs}; return; end
        j = find([fs.f.sensor] == 5, 1);
        if isempty(j) || t < fs.f(j).t_on - 1e-9
            fs.last_lid = sc;
            varargout = {sc, fs};  return;
        end
        f = fs.f(j);  dt_on = t - f.t_on;
        switch f.type
            case 'bias',  sc.range = lid_offset(sc.range, f.b, p);
            case 'drift', sc.range = lid_offset(sc.range, f.rate * dt_on, p);
            case 'stuck'
                if isempty(fs.last_lid), fs.last_lid = sc; end   % stuck from wake: first scan (A56)
                if ~isempty(fs.last_lid)              % same scan again (ranges and angle grid)
                    sc.range = fs.last_lid.range;
                    if isfield(sc, 'ang_off'), sc.ang_off = fs.last_lid.ang_off; end
                end
            case 'outliers'                           % random false returns on target points
                v = find(isfinite(sc.range));
                h = v(rand(1, numel(v)) < f.prob);
                sz = arrayfun(@(~) out_size(f.mag), h);
                sc.range(h) = lid_offset(sc.range(h) + sz, 0, p);
            case 'point_loss'                         % a share of the returns never comes back
                v = find(isfinite(sc.range));
                sc.range(v(rand(1, numel(v)) < f.frac)) = NaN;
            case 'loss'
                if dt_on < f.dur - 1e-9, sc = []; end
            case 'disconnect', sc = [];
            otherwise, error('fault_inject: unknown type %s.', f.type);
        end
        varargout = {sc, fs};
    case 'truth'
        [fs, t] = deal(varargin{:});
        act = false(1, 5);
        if isempty(fs.f), varargout = {act}; return; end
        for j = 1:numel(fs.f)
            f = fs.f(j);
            on = t >= f.t_on - 1e-9;
            if strcmp(f.type, 'loss'), on = on && t < f.t_on + f.dur - 1e-9; end
            act(f.sensor) = act(f.sensor) || on;
        end
        varargout = {act};
    otherwise
        error('fault_inject: unknown mode %s.', mode);
end
end


function rd = rng_offset(rd, s, d, p)
% Add d metres to a valid ranger reading, on the 1 cm grid, clamped at 0.2 m (D3).
if ~rd.valid(s), return; end
r = round((rd.range(s) + d) / p.rng.quant) * p.rng.quant;
if r < p.rng.range_min, r = p.rng.range_min; rd.status(s) = 2; end
rd.range(s) = r;
end


function rd = rng_missing(rd, s)
% No frame arrives from ranger s.
rd.rx(s) = false;  rd.range(s) = NaN;  rd.valid(s) = false;  rd.amp(s) = NaN;  rd.status(s) = NaN;
end


function r = lid_offset(r, d, p)
% Add d metres to every LiDAR return, on the 1 cm grid; drop points below
% the 5 cm minimum (no return).
r = round((double(r) + d) / p.lid.quant) * p.lid.quant;
r(r < p.lid.range_min) = NaN;
end


function d = out_size(mag)
% One outlier: size uniform in [mag(1), mag(2)], random sign.
d = (mag(1) + rand * (mag(2) - mag(1))) * (2 * (rand < 0.5) - 1);
end
