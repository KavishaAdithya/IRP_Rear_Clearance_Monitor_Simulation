function run = o2_run(p, kind, v_kmh, sr, phase, L)
% o2_run  Closed-loop run struct for O2 (step 7). Start at the farthest
%   corner (x = 16 m, App. A) at speed v_kmh, sensors on, the lamp drives the
%   driver.
%   kind 'rear': rear-led straight truck, psi = gamma = 0, start y0 =
%                p.o2.rear_led_y0 (A41, D19): only the rear warnings show.
%   kind 'lat' : lateral-led worst truck (3 / 10 deg), start y0 =
%                p.o2.lat_led_y0 (A42): the lateral stop shows at speed.
%   sr (default nominal), phase = LiDAR timing phase 0-9 (default 0),
%   L = container length (default 40 ft).
if nargin < 4 || isempty(sr), sr = sensor_realisation(p, 'nominal'); end
if nargin < 5 || isempty(phase), phase = 0; end
if nargin < 6 || isempty(L), L = p.veh.container_len_40ft; end
switch kind
    case 'rear', psi = 0;              gamma = 0;                     y0 = p.o2.rear_led_y0;
    case 'lat',  psi = p.veh.yaw_max;  gamma = p.veh.articulation_max; y0 = p.o2.lat_led_y0;
    otherwise, error('o2_run: unknown kind %s', kind);
end
run = struct('x0', p.veh.farthest_corner_x, 'y0', y0, 'psi', psi, 'gamma', gamma, ...
             'v0', v_kmh / 3.6, 'L', L, 'sensors', true, 'closed_loop', true, ...
             'lid_phase', phase, 'sr', sr);
end
