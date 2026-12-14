function cv = coverage_pose(L, x_r, psi, lat, p, bay, sr, which)
% coverage_pose  What the realistic sensors see of one still container (O5).
%   Inputs:
%     L      container length [m]
%     x_r    x of the rear corner nearest the wall [m] (CA2 §6.5 "x_r")
%     psi    trailer yaw [rad], + = front away from the wall (rear closing on it)
%     lat    lateral gap of the container point nearest the wall [m]. For
%            psi >= 0 that is the rear near corner; for psi < 0 the front near corner.
%     p, bay, sr   default_params, bay_geometry, sensor_realisation ('nominal')
%     which  optional 'both' (default), 'rng' or 'lid': which sensors to run
%   Output cv (struct):
%     reachable   rear gap > 0 (else the pose is inside the platform; all else NaN)
%     rear_gap    true rear gap [m]
%     rng_truth   1x4 true lateral gap at each ranger x, NaN = not beside it
%     rng_rule    1x4 CA2 §6.5 rule x_r <= x_i <= x_r + L
%     rng_valid   1x4 sensor says valid
%     rng_err     1x4 reading - truth [m] (NaN if invalid or not beside)
%     rng_need    1x4 beside and truth <= needed reach (1.7 m): must read
%     rng_hole    1x4 needed but invalid (a blind spot of that ranger)
%     rng_phantom 1x4 valid but not beside the container (should never happen)
%     rng_used    1x4 valid and |err| <= seen_tol: the ranger measures the gap
%     n_rear, n_side, n_cont   LiDAR valid samples on the rear face, the near
%                 side, and anywhere on the container
%     rear_err    LiDAR: nearest rear-face sample x - true rear gap [m]
%     corner_err  LiDAR: distance from the true rear near corner to the nearest
%                 rear-face sample (where the cluster ends on the wall side) [m]
%     rear_seen, corner_seen   cluster >= 5 points and error <= seen_tol
%     shortfall   (smallest true gap at any point a sensor measures) - lat [m]
%     lat_blind   no sensor measures a point within seen_tol of the nearest point
%     rear_blind  ~rear_seen
%   No random error (nominal realisation): coverage is about which samples are
%   valid, and the error terms never change validity (steps 4b, 4d).

if nargin < 8 || isempty(which), which = 'both'; end
do_rng = ~strcmp(which, 'lid');
do_lid = ~strcmp(which, 'rng');
n = p.rng.n;
tol = p.cov.seen_tol;

% Place the container so that its point nearest the wall is at y = lat.
% Nearest point: rear near corner (y_r) or front near corner (y_r + L sin psi).
y_r = lat - min(0, L * sin(psi));
g = container_geometry(struct('x', x_r, 'y', y_r, 'psi', psi, 'gamma', 0), L, p);

cv.reachable = g.rear_gap > 0;
cv.rear_gap  = g.rear_gap;
nan4 = NaN(1, n);  f4 = false(1, n);
cv.rng_truth = nan4; cv.rng_rule = f4; cv.rng_valid = f4; cv.rng_err = nan4;
cv.rng_need = f4; cv.rng_hole = f4; cv.rng_phantom = f4; cv.rng_used = f4;
cv.n_rear = NaN; cv.n_side = NaN; cv.n_cont = NaN;
cv.rear_err = NaN; cv.corner_err = NaN; cv.rear_seen = false; cv.corner_seen = false;
cv.shortfall = NaN; cv.lat_blind = false; cv.rear_blind = false;
if ~cv.reachable, return; end

%% Rangers (TF-Luna L1-L4)
if do_rng
    rd = ranger_model(g, bay, p, sr);
    xi = p.rng.x(:)';
    cv.rng_truth   = g.lat_gap_rng;
    beside         = ~isnan(cv.rng_truth);
    cv.rng_rule    = (x_r <= xi) & (xi <= x_r + L);          % CA2 §6.5
    cv.rng_valid   = rd.valid;
    cv.rng_err     = rd.range - cv.rng_truth;
    cv.rng_need    = beside & cv.rng_truth <= p.rng.needed_reach;
    cv.rng_hole    = cv.rng_need & ~rd.valid;
    % "Beside" uses the beam centre line. The 2 deg beam is wider: a ranger just
    % past a container end can still get light back from its outer rays. That is
    % a true reading of the container, not a phantom. A phantom is a valid
    % reading with no container anywhere inside the beam.
    half = rd.range * tan(p.rng.beam / 2) + 1e-9;      % half spot width at the reading
    xc = g.outline(1:4, 1);
    in_beam = (xi >= min(xc) - half) & (xi <= max(xc) + half);
    cv.rng_phantom = rd.valid & ~beside & ~in_beam;
    cv.rng_used    = rd.valid & beside & abs(cv.rng_err) <= tol;
end

%% LiDAR (RPLIDAR S3)
if do_lid
    sc = lidar_model(g, bay, p, sr, 0);
    P = sc.xy;
    d_rear = seg_dist(P, g.rear_near, g.rear_far);
    d_side = seg_dist(P, g.rear_near, g.front_near);
    d_cont = min([d_rear, d_side, ...
                  seg_dist(P, g.rear_far, g.front_far), ...
                  seg_dist(P, g.front_near, g.front_far)], [], 2);
    on = 1e-6;                                   % samples lie exactly on a face (no error)
    rear = d_rear < on;
    cv.n_rear = nnz(rear);
    cv.n_side = nnz(d_side < on & ~rear);
    cv.n_cont = nnz(d_cont < on);
    if cv.n_rear > 0
        R = P(rear, :);
        cv.rear_err   = min(R(:, 1)) - g.rear_gap;           % rear gap = nearest x
        cv.corner_err = min(sqrt(sum((R - g.rear_near).^2, 2)));
    end
    enough = cv.n_rear >= p.proc.lid_cluster_min;            % §6.9: >= 5 points
    cv.rear_seen   = enough && cv.rear_err   <= tol;
    cv.corner_seen = enough && cv.corner_err <= tol;
    cv.rear_blind  = ~cv.rear_seen;
end

%% Is the point nearest the wall measured?
% Smallest true gap over every point a sensor measures: each usable ranger, and
% the rear near corner if the LiDAR finds it. If that is more than seen_tol above
% the true nearest gap, the monitor cannot see the nearest point: blind.
if do_rng && do_lid
    m = cv.rng_truth(cv.rng_used);
    if cv.corner_seen, m = [m, g.rear_near(2) - p.site.wall_y]; end
    if isempty(m)
        cv.shortfall = Inf;
    else
        cv.shortfall = min(m) - g.lat_gap;
    end
    cv.lat_blind = cv.shortfall > tol;
end
end

function d = seg_dist(P, A, B)
% Distance from each row of P to the segment A-B.
AB = B - A;
t = ((P(:, 1) - A(1)) * AB(1) + (P(:, 2) - A(2)) * AB(2)) / (AB * AB');
t = min(max(t, 0), 1);
d = sqrt((P(:, 1) - A(1) - t * AB(1)).^2 + (P(:, 2) - A(2) - t * AB(2)).^2);
end
