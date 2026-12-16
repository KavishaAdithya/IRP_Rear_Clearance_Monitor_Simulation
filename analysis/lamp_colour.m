function c = lamp_colour(lamp, p, t)
% lamp_colour  RGB colour of the lamp state (CA2 Table 09) for plots.
%   Inputs: lamp code (p.lamp), p, optional time t [s] for the flashing
%   patterns (2 Hz rear caution / rear stop, 1 Hz amber-red alternating for
%   degraded). Without t, a flashing state is drawn steady. Dark (OFF) and
%   the off phase of a flash are drawn grey.
LP = p.lamp;
G = [0 0.65 0];  A = [1 0.6 0];  R = [0.85 0 0];  K = [0.6 0.6 0.6];
if nargin < 3, t = []; end
fl = @(hz) isempty(t) || mod(t * hz, 1) < 0.5;            % first half of each period: on
switch lamp
    case LP.CLEAR,        c = G;
    case LP.LAT_CAUTION,  c = A;
    case LP.REAR_CAUTION, if fl(p.lamp.flash_hz_rear), c = A; else, c = K; end
    case LP.LAT_STOP,     c = R;
    case LP.REAR_STOP,    if fl(p.lamp.flash_hz_rear), c = R; else, c = K; end
    case LP.DEGRADED,     if fl(p.lamp.flash_hz_degraded), c = A; else, c = R; end
    otherwise,            c = K;                           % OFF or unknown
end
end
