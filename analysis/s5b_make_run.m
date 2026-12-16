function run = s5b_make_run(p, psi, gamma, L, phase)
% Scripted open-loop run (as S5a part D): caution at x = 11 m, stop at the
% 1.0 m rear gap by truth; start y back-solved for the docked gap (D9).
run = struct('x0', p.veh.farthest_corner_x, 'y0', p.run.y0, 'psi', psi, 'gamma', gamma, ...
             'v0', p.drv.approach_speed, 'L', L, 'sensors', false);
run.events = struct('type', {'caution', 'stop'}, 'trigger', {'x', 'rear_gap'}, ...
                    'value', {11.0, p.thr.rear_stop});
run = align_start_y0(p, run);
run.sensors = true;  run.lid_phase = phase;
end
