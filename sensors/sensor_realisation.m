function sr = sensor_realisation(p, mode)
% sensor_realisation  Sensor and target properties that stay FIXED during one
%   docking run but change from run to run (paint, mounting offsets, drift...).
%   Inputs: p (default_params), mode 'nominal'. Output: struct sr.
%   Why a separate struct: the sensor models must not draw these values
%   themselves, or every 10 ms frame would see a different paint colour.
%   Drawing them once per run, here, also makes a run repeatable from its seed.
%   Step 4a: 'nominal' only (deterministic). Step 4b adds 'random' and the
%   ranger error terms; step 4d adds the LiDAR terms.

if nargin < 2, mode = 'nominal'; end
switch mode
    case 'nominal'
        sr.mode = 'nominal';
        sr.paint_refl = p.sens.paint_refl_nominal;   % container paint reflectivity (0-1)
    otherwise
        error('sensor_realisation: mode %s is not built yet.', mode);
end
end
