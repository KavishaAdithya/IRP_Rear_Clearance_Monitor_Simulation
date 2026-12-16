function run = s5c_run(p, psi, gamma, L, phase)
% s5c_run  Closed-loop run struct for step 5c: start at the farthest corner
%   (x = 16 m) at the approach speed, sensors on, the lamp drives the driver,
%   no scripted events. y0 is a placeholder: set it with align_start_y0 (D13).
run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, 'psi', psi, 'gamma', gamma, ...
             'v0', p.drv.approach_speed, 'L', L, 'sensors', true, 'closed_loop', true, ...
             'lid_phase', phase);
end
