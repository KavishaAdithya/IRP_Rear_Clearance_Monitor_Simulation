function [segs, is_container] = scene_segments(g, bay)
% scene_segments  Surfaces the sensors can see, as line segments (plan view).
%   Inputs: g (container_geometry), bay (bay_geometry). Outputs: segs Mx4 rows
%   [x1 y1 x2 y2]; is_container Mx1 true for the four container edges.
%   The wall is included so LiDAR beams pointing along it return the wall, as
%   they would on site. The platform face is left out for now (beams towards -x
%   are masked by the monitor anyway).

o = g.outline;                                   % 5x2 closed outline
c = [o(1:4, :), o(2:5, :)];                      % 4 container edges
w = [bay.wall_x(1), bay.wall_y(1), bay.wall_x(2), bay.wall_y(2)];
segs = [c; w];
is_container = [true(4, 1); false];
end
