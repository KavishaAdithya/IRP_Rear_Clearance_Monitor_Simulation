function [segs, is_container, refl] = scene_segments(g, bay, full, paint_refl)
% scene_segments  Surfaces the sensors can see, as line segments (plan view).
%   Inputs: g (container_geometry), bay (bay_geometry), optional full (default
%   false) and paint_refl (container paint, needed when full is true).
%   Outputs: segs Mx4 rows [x1 y1 x2 y2]; is_container Mx1 true for the four
%   container edges; refl Mx1 reflectivity of each segment (full scene only).
%
%   full = false (perfect sensors, step 3; and the rangers, which only look
%   out from the wall): container + bay wall from the platform face to the bay end.
%   full = true (realistic LiDAR, step 4c): container + the building as found on
%   site (decision D1): the wall continued behind the platform face to
%   x = bldg_x_back, and the building back face across the platform.
%   The platform face (0-1.22 m high) is left out in both: the 2.0 m LiDAR plane
%   passes over it (H10), and the rangers look away from it.

if nargin < 3 || isempty(full), full = false; end

o = g.outline;                                   % 5x2 closed outline
c = [o(1:4, :), o(2:5, :)];                      % 4 container edges

if ~full
    w = [bay.wall_x(1), bay.wall_y(1), bay.wall_x(2), bay.wall_y(2)];
    segs = [c; w];
    is_container = [true(4, 1); false];
    refl = [];
    return;
end

yr = bay.platform_y_range;
wall = [bay.bldg_x_back, bay.wall_y(1), bay.wall_x(2), bay.wall_y(2)];   % building wall
back = [bay.bldg_x_back, yr(1), bay.bldg_x_back, yr(2)];                 % building back face
segs = [c; wall; back];
is_container = [true(4, 1); false(2, 1)];
refl = [paint_refl * ones(4, 1); bay.bldg_refl; bay.bldg_refl];
end
