function F = l3_run(p, rs, ang, est, g, n)
% l3_run  S9b helper: n LiDAR scans in a row with the same estimate est and
%   the same filtered ranger gaps g, through fault_layers (Layer 3 checks).
F = fault_layers('init', p);
for k = 1:n
    [F, ~] = fault_layers('scan', F, 0.1 * k, rs, ang, est, g, p);
end
end
