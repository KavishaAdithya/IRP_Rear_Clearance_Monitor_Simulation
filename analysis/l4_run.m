function [F, tb] = l4_run(p, rs, ang, est, b, tb)
% l4_run  S9b helper: a still container seen by L3 and L4 for 3 s; the LiDAR
%   scans every 0.1 s (same estimate est), the rangers read the true side
%   (est.corner_gap, yaw 0) and L4 reads b metres more from tb on. Runs
%   fault_layers 'scan' and 'step' (EKF, Layer 4).
F = fault_layers('init', p);
for k = 1:300
    t = k * p.sim.dt;
    g = [NaN NaN est.corner_gap est.corner_gap];
    if t >= tb - 1e-9, g(4) = g(4) + b; end
    got = mod(k, 10) == 0;
    if got, [F, ~] = fault_layers('scan', F, t, rs, ang, est, g, p); end
    F = fault_layers('step', F, t, g, got, p);
end
end
