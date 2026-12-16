function g = container_geometry(state, L, p)
% container_geometry  Container outline from the state. Inputs: state (x, y of the
%   rear corner nearest the wall, psi), container length L, p. Output: struct g
%   with the four corners, outline, near-side line, true rear gap and lateral gap.

psi = state.psi;
u = [cos(psi), sin(psi)];     % unit vector along the container, rear -> front
n = [-sin(psi), cos(psi)];    % unit vector across the rear face, wall -> bay
W = p.veh.container_width;

g.rear_near  = [state.x, state.y];          % rear corner nearest the wall
g.rear_far   = g.rear_near + W * n;         % other rear corner
g.front_near = g.rear_near + L * u;
g.front_far  = g.rear_far  + L * u;

% Closed outline for plotting (rear near -> rear far -> front far -> front near).
g.outline = [g.rear_near; g.rear_far; g.front_far; g.front_near; g.rear_near];

% Near-side line (the side facing the wall).
g.near_line = [g.rear_near; g.front_near];

% True rear gap: nearest rear-face corner to the platform face.
g.rear_gap = min(g.rear_near(1), g.rear_far(1)) - p.site.platform_x;

% True lateral gap: closest point of the outline to the wall.
g.lat_gap = min(g.outline(:, 2)) - p.site.wall_y;

% True lateral gap at each wall ranger x position: lowest y of the container
% outline at x = x_i (straight-line interpolation along each edge that spans
% x_i), minus the wall y. Usually the near side; for a few cm the slanted rear
% face when yawed. NaN where the ranger is not beside the container. This is the
% ground truth for the rangers; ranger_model.m finds the point by ray casting.
xr = p.rng.x(:)';
g.lat_gap_rng = NaN(size(xr));
for e = 1:4
    a = g.outline(e, :);  b = g.outline(e + 1, :);
    if abs(b(1) - a(1)) < 1e-12, continue; end      % edge parallel to the beam
    s = (xr - a(1)) / (b(1) - a(1));
    on = s >= 0 & s <= 1;
    y = a(2) + s * (b(2) - a(2)) - p.site.wall_y;
    g.lat_gap_rng(on) = min(g.lat_gap_rng(on), y(on));   % min ignores NaN
end

% Width-wise position against the platform: offset of the rear-face centre from
% the platform centreline (+ = towards the bay), how far the far rear corner
% hangs past the platform's far edge, and whether the dock is acceptable (D9):
% near rear corner on the platform, overhang no more than p.dock.overhang_max.
rear_centre_y = 0.5 * (g.rear_near(2) + g.rear_far(2));
g.align_offset = rear_centre_y - p.site.platform_y_centre;
yr = p.site.platform_y_range;
g.overhang = max(0, g.rear_far(2) - yr(2));
g.aligned = g.rear_near(2) >= yr(1) - 1e-9 && g.overhang <= p.dock.overhang_max + 1e-9;
end
