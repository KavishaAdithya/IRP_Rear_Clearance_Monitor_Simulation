function run = s5d_run(p, psi, gamma, L, phase, y0)
% s5d_run  Closed-loop run struct for step 5d: start at the farthest corner
%   (x = 16 m) at the approach speed with the drawn or given start y0 (D16,
%   no back-solve), sensors on, the lamp drives the driver. The lateral stop
%   rule comes from p.drv.lat_stop_rule ('correct' for 5d).
run = struct('x0', p.veh.farthest_corner_x, 'y0', y0, 'psi', psi, 'gamma', gamma, ...
             'v0', p.drv.approach_speed, 'L', L, 'sensors', true, 'closed_loop', true, ...
             'lid_phase', phase);
end
