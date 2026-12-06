function bay = bay_geometry(p)
% bay_geometry  Fixed site layout. Input: p (default_params). Output: struct bay
%   with the wall line, platform face line, platform width span and sensor positions.

% Wall: runs along x at y = wall_y, from the platform face to the bay end.
bay.wall_x = [p.site.platform_x, p.site.bay_length];
bay.wall_y = [p.site.wall_y, p.site.wall_y];

% Platform face: the line x = platform_x. The truck must stop before it.
bay.platform_x = p.site.platform_x;

% Platform width runs across the bay (y). The truck docks centred on it.
bay.platform_y_range  = p.site.platform_y_range;
bay.platform_y_centre = p.site.platform_y_centre;
bay.platform_height   = p.site.platform_height;

% Building (site inspection): the wall continues behind the platform face to
% x = building_x_back, where a back face closes the platform. Used by the
% realistic LiDAR scene only; wall_x above stays the bay wall for plots.
bay.bldg_x_back = p.site.building_x_back;
bay.bldg_refl   = p.site.building_reflectivity;

% Wall-mounted rangers L1..L4 (all on the wall line).
bay.rng_x = p.rng.x(:)';
bay.rng_y = p.rng.y * ones(1, p.rng.n);

% LiDAR post (lid.y is still open, so it may be NaN).
bay.lid_x = p.lid.x;
bay.lid_y = p.lid.y;
end
