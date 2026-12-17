function [pd, d] = draw_driver(p, factor)
% draw_driver  Draw one driver for one run (step 7b onwards, A39).
%   Inputs: p, factor (default 1) = multiplier on every sigma (the Guide §3
%   sensitivity check uses 2). Outputs: pd = p with p.drv.reaction_time,
%   brake_lag, decel and lamp_response replaced by the draws; d = struct
%   with the draws and the standard-normal values z behind them.
%   Each value = CA2 value + factor x sigma x z, where z is standard normal
%   cut at +-p.drv.spread.trunc (redrawn if outside). Normal because these
%   are human timing and braking (Guide §3); centred on the CA2 value
%   because a CA2 nominal is the mean of its range (Guide §3A row A).
%   The three z values are drawn first, in a fixed order, from MATLAB's
%   global stream, so the same seed gives the same z for any factor: a
%   factor-2 driver is the factor-1 driver with every deviation doubled.
%   The resume delay (A36) and speed-up (A37) stay fixed: they change run
%   time only. driver_model acts on whole 10 ms steps (A44 note).
if nargin < 2 || isempty(factor), factor = 1; end
sp = p.drv.spread;
z = zeros(1, 3);
for j = 1:3
    z(j) = randn;
    while abs(z(j)) > sp.trunc
        z(j) = randn;
    end
end
d.z = z;
d.reaction  = p.drv.reaction_time + factor * sp.reaction  * z(1);
d.brake_lag = p.drv.brake_lag     + factor * sp.brake_lag * z(2);
d.decel     = p.drv.decel         + factor * sp.decel     * z(3);
assert(d.reaction > 0 && d.brake_lag >= 0 && d.decel > 0, ...
       'draw_driver: factor %.1f gives a non-physical driver.', factor);
pd = p;
pd.drv.reaction_time = d.reaction;
pd.drv.brake_lag     = d.brake_lag;
pd.drv.decel         = d.decel;
pd.drv.lamp_response = d.reaction + d.brake_lag;
end
