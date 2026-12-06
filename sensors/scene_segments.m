function [segs, is_container, meta] = scene_segments(g, bay, sr)
% scene_segments  Surfaces the sensors can see, as line segments (plan view).
%   Inputs: g (container_geometry), bay (bay_geometry), optional sr
%   (draw_sensor_realisation). Outputs: segs Mx4 rows [x1 y1 x2 y2];
%   is_container Mx1 true for the four container edges; meta (only with sr)
%   with per-segment refl, zlo, zhi [m] and unit normal (M x 2).
%   Without sr (perfect sensors, step 3): container + bay wall only.
%   With sr (realistic sensors, step 4): the full site confirmed on inspection:
%   container, building wall (continued behind the platform face), building
%   back face and the platform face (0 - 1.22 m high, so a 2.0 m scan passes over it).

o = g.outline;                                   % 5x2 closed outline
c = [o(1:4, :), o(2:5, :)];                      % 4 container edges

if nargin < 3 || isempty(sr)
    w = [bay.wall_x(1), bay.wall_y(1), bay.wall_x(2), bay.wall_y(2)];
    segs = [c; w];
    is_container = [true(4, 1); false];
    meta = [];
    return;
end

xb = bay.bldg_x_back;
yr = bay.platform_y_range;
wall  = [xb, bay.wall_y(1), bay.wall_x(2), bay.wall_y(2)];   % building wall
back  = [xb, yr(1), xb, yr(2)];                              % building back face
plat  = [bay.platform_x, yr(1), bay.platform_x, yr(2)];      % platform face
segs = [c; wall; back; plat];
is_container = [true(4, 1); false(3, 1)];

meta.refl = [sr.paint_refl * ones(4, 1); bay.bldg_refl; bay.bldg_refl; bay.bldg_refl];
meta.zlo  = [sr.cont_zlo * ones(4, 1); 0; 0; 0];
meta.zhi  = [sr.cont_zhi * ones(4, 1); Inf; Inf; bay.platform_height];
d = segs(:, 3:4) - segs(:, 1:2);
meta.normal = [-d(:, 2), d(:, 1)] ./ sqrt(sum(d.^2, 2));
end
