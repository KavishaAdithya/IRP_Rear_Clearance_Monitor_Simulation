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

% Width-wise alignment with the platform: offset of the rear-face centre from
% the platform centreline (+ = towards the bay), and whether both rear corners
% lie within the platform width.
rear_centre_y = 0.5 * (g.rear_near(2) + g.rear_far(2));
g.align_offset = rear_centre_y - p.site.platform_y_centre;
yr = p.site.platform_y_range;
g.aligned = g.rear_near(2) >= yr(1) - 1e-9 && g.rear_far(2) <= yr(2) + 1e-9;
end
