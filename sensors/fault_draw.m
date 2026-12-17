function faults = fault_draw(p, type, sensor)
% fault_draw  Step 9a: draw one fault of a CA2 §7.6 type (sizes A50-A56).
%   Inputs: p, type (one of p.flt.fault_types), sensor (optional: 1-4 ranger,
%   5 LiDAR; [] = drawn uniformly from the sensors the type applies to, A56).
%   Output: struct array for fault_inject (2 entries for 'simultaneous').
%   The onset t_on is left NaN: the experiment sets it (step 9d draws it
%   while the faulty sensor sees the container, D21).
%   Uses the global random stream. Draw the fault from its own seed BEFORE
%   the run's draws reseed the stream, so the run's sensor noise is the same
%   as in the healthy run of the same seed (step 9d).
if nargin < 3, sensor = []; end
fi = p.fi;
switch type
    case 'simultaneous'
        % Two different sensors, each with its own single-sensor fault (A55).
        s = randperm(5, 2);
        if ~isempty(sensor), s(1) = sensor; s(2) = pick(setdiff(1:5, sensor)); end
        faults = [one(p, pick(fi.simult_types), s(1)), one(p, pick(fi.simult_types), s(2))];
    case 'point_loss'
        faults = one(p, type, 5);                  % LiDAR only
    otherwise
        if isempty(sensor), sensor = randi(5); end
        faults = one(p, type, sensor);
end
end


function f = one(p, type, s)
% One single-sensor fault with its drawn size.
fi = p.fi;  U = @(r) r(1) + rand * (r(2) - r(1));  sg = 2 * (rand < 0.5) - 1;
f = struct('type', type, 'sensor', s, 't_on', NaN, 'b', 0, 'rate', 0, 'dur', 0, ...
           'prob', 0, 'mag', [0 0], 'frac', 0);
switch type
    case 'bias',       f.b = sg * U(fi.bias_mag);                       % A50
    case 'drift',      f.rate = sg * U(fi.drift_rate);                  % A51
    case 'loss',       f.dur = U(fi.loss_dur);                          % A52
    case 'outliers'                                                     % A53
        f.mag = fi.outlier_mag;
        if s == 5, f.prob = fi.lid_outlier_prob; else, f.prob = fi.rng_outlier_prob; end
    case 'point_loss', f.frac = U(fi.point_loss_frac);                  % A54
    case {'stuck', 'disconnect'}                                        % no size (A56)
    otherwise, error('fault_draw: unknown type %s.', type);
end
end


function x = pick(c)
% One element of c, uniformly.
if iscell(c), x = c{randi(numel(c))}; else, x = c(randi(numel(c))); end
end
