function [r, seg_id] = ray_cast(origin, dirs, segs, r_max)
% ray_cast  Nearest hit of each ray on a set of line segments (plan view).
%   Inputs: origin 1x2, dirs Kx2 unit vectors, segs Mx4 rows [x1 y1 x2 y2],
%   optional r_max (default Inf). Outputs: r Kx1 range to the nearest hit (NaN if
%   no hit within r_max), seg_id Kx1 index of the segment hit (0 if none).
%   Ray: origin + t*d, t > 0. Segment: a + u*(b - a), 0 <= u <= 1.

if nargin < 4, r_max = Inf; end
eps_t = 1e-9;                         % ignore hits at the origin itself


% Ray cast model that computes the minimum interception of ray and segment
dx = dirs(:, 1);  dy = dirs(:, 2);                    % K x 1
ax = segs(:, 1)'; ay = segs(:, 2)';                   % 1 x M
ex = segs(:, 3)' - ax;  ey = segs(:, 4)' - ay;
qx = ax - origin(1);  qy = ay - origin(2);

den = dx .* ey - dy .* ex;                            % cross(d, e), K x M
t = (qx .* ey - qy .* ex) ./ den;                     % cross(q, e) / den
u = (qx .* dy - qy .* dx) ./ den;                     % cross(q, d) / den

%Validity checks
ok = abs(den) > 1e-12 & t > eps_t & u >= 0 & u <= 1 & t <= r_max;
t(~ok) = Inf;

[r, seg_id] = min(t, [], 2);
miss = isinf(r);
r(miss) = NaN;
seg_id(miss) = 0;
end
