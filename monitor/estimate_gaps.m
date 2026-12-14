function est = estimate_gaps(rf, lp, p)
% estimate_gaps  Gaps from filtered readings (step 5a). Inputs: rf from
%   preprocess('rng') (or [] if none yet), lp from preprocess('lid') (or []).
%   Output est:
%     rng_gap    1 x 4 lateral gap at each ranger [m], NaN = unavailable
%     lid_ok     LiDAR found the container rear face this scan
%     rear_gap   rear gap: rear-face corner nearest the platform [m]
%     corner_gap lateral gap of the rear corner nearest the wall, "a" [m]
%     psi        yaw from the rear-face line [rad], + anticlockwise
%     x_r        x of that rear near corner [m]
%     y_pred     1 x 4 gap predicted at each ranger from a and psi (CA2 §7.3)
%     t_meas     mean sample time of the rear-face points, before delivery [s]
%     lat_gap    smallest available lateral gap (rangers and corner) [m]
%                CA2 §5.3: the smaller valid gap always wins.
%   The rear face is a straight line. Its points are fitted as x = c + m*y
%   (least squares; x on y because the face runs nearly along y). The face
%   direction is n = (-sin psi, cos psi), so dx/dy = -tan psi and psi = -atan(m).
%   The ends of the face are the lowest and highest y of the cluster.

n = p.rng.n;
est.rng_gap = NaN(1, n);
if ~isempty(rf), est.rng_gap = rf.gap; end

est.lid_ok = false;  est.rear_gap = NaN;  est.corner_gap = NaN;  est.psi = NaN;
est.x_r = NaN;  est.y_pred = NaN(1, n);  est.t_meas = NaN;
if ~isempty(lp) && lp.ok
    X = lp.xy(:, 1);  Y = lp.xy(:, 2);
    A = [ones(numel(Y), 1), Y];
    cm = A \ X;                                % [c; m]
    y_lo = min(Y);  y_hi = max(Y);
    x_lo = cm(1) + cm(2) * y_lo;               % fitted x at the wall-side end
    x_hi = cm(1) + cm(2) * y_hi;               % fitted x at the far end
    est.lid_ok = true;
    est.psi = -atan(cm(2));
    est.rear_gap = min(x_lo, x_hi) - p.site.platform_x;
    est.corner_gap = y_lo - p.site.wall_y;
    est.x_r = x_lo;
    est.y_pred = est.corner_gap + (p.rng.x - est.x_r) * tan(est.psi);
    est.t_meas = mean(lp.t_offset);
end

g = [est.rng_gap, est.corner_gap];
g = g(~isnan(g));
if isempty(g), est.lat_gap = NaN; else, est.lat_gap = min(g); end
end
