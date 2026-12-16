function fig = plot_run(out, p, file_out)
% plot_run  Plan view of one run. Inputs: out (from simulate_run), p, optional
%   PNG file name. Output: figure handle. Shows wall, platform, start and end
%   container outline, rear-corner path, event points and threshold lines.
%   Closed-loop runs (step 6): the rear-corner path is also drawn in the lamp
%   colour shown at each point (lamp_colour, CA2 Table 09), and the lateral
%   stop, straightening (D16) and resume points are marked.

bay = bay_geometry(p);
lg = out.log;  run = out.run;
g0 = container_geometry(state_at(lg, 1), run.L, p);
g1 = container_geometry(state_at(lg, numel(lg.t)), run.L, p);

margin = 0.5;    % blank space around the drawing [m] (presentation only)
blk_depth = 1.0; % drawn depth of the platform block behind its face [m] (presentation only)
y_top = max([g0.outline(:, 2); g1.outline(:, 2); bay.platform_y_range(2)]) + margin;
x_end = max([g0.outline(:, 1); bay.wall_x(2)]) + margin;
x_min = bay.platform_x - blk_depth;

fig = figure('Visible', 'off', 'Position', [100 100 1100 420]);
hold on;
draw_site(bay, x_min);
draw_thresholds(bay, p, y_top, x_end);
plot(g0.outline(:, 1), g0.outline(:, 2), 'b--', 'LineWidth', 1.2);
plot(g1.outline(:, 1), g1.outline(:, 2), 'b-',  'LineWidth', 1.8);
plot(lg.x, lg.y, 'k-', 'LineWidth', 1.5);
draw_events(out);
if any(~isnan(lg.lamp)), draw_lamp_path(lg, p); end
hold off;

axis equal;  box on;  grid on;
xlim([x_min, x_end]);  ylim([-0.3, y_top]);
xlabel('x along wall from platform face (m)');
ylabel('y out from wall (m)');
title(sprintf(['Plan view: \\psi = %.1f deg, \\gamma = %.1f deg, v_0 = %.1f km/h, ' ...
               'end = %s, rear gap = %.2f m, lat gap = %.2f m, align offset = %+.3f m'], ...
              rad2deg(run.psi), rad2deg(run.gamma), run.v0 * 3.6, out.reason, ...
              lg.rear_gap(end), lg.lat_gap(end), lg.align_offset(end)));
legend_entries();

if nargin >= 3 && ~isempty(file_out)
    print(fig, file_out, '-dpng', '-r150');
end
end


function s = state_at(lg, k)
% Rebuild the state struct from one log row.
s = struct('x', lg.x(k), 'y', lg.y(k), 'psi', lg.psi(k), 'gamma', lg.gamma(k));
end


function draw_site(bay, x_min)
% Wall line, platform block (spanning its width across the bay), platform
% centreline and wall-mounted rangers.
x1 = bay.platform_x;
y0 = bay.platform_y_range(1);  y1 = bay.platform_y_range(2);
fill([x_min x1 x1 x_min], [y0 y0 y1 y1], [0.8 0.8 0.8], 'EdgeColor', 'none');
plot([x_min bay.wall_x(2)], bay.wall_y, 'k-', 'LineWidth', 3);
plot([x1 x1], [y0 y1], 'k-', 'LineWidth', 2);
plot([x1 bay.wall_x(2)], bay.platform_y_centre * [1 1], 'm--', 'LineWidth', 1);
plot(bay.rng_x, bay.rng_y, 'ks', 'MarkerFaceColor', 'y', 'MarkerSize', 7);
plot(bay.lid_x, bay.lid_y, 'kd', 'MarkerFaceColor', 'c', 'MarkerSize', 8);   % NaN draws nothing
text(0.5 * (x_min + x1), 0.5 * (y0 + y1), 'platform', ...
     'HorizontalAlignment', 'center', 'Rotation', 90);
end


function draw_thresholds(bay, p, y_top, x_end)
% Lateral thresholds (lines parallel to the wall) and rear thresholds.
yw = bay.wall_y(1);  xp = bay.platform_x;
plot([xp x_end], yw + p.thr.lat_caution * [1 1], '-.', 'Color', [1 0.6 0]);
plot([xp x_end], yw + p.thr.lat_stop    * [1 1], '-.', 'Color', [0.85 0 0]);
plot(xp + p.thr.rear_caution * [1 1], [yw y_top], ':', 'Color', [1 0.6 0], 'LineWidth', 1.5);
plot(xp + p.thr.rear_stop    * [1 1], [yw y_top], ':', 'Color', [0.85 0 0], 'LineWidth', 1.5);
end


function draw_lamp_path(lg, p)
% Rear-corner path in the lamp colour, one dot every 0.1 s (closed loop).
for k = 1:10:numel(lg.t)
    plot(lg.x(k), lg.y(k), '.', 'Color', lamp_colour(lg.lamp(k), p), 'MarkerSize', 10);
end
kc = find(lg.corr == 2, 1);
if ~isempty(kc)
    plot(lg.x(kc), lg.y(kc), 'kp', 'MarkerFaceColor', 'w', 'MarkerSize', 12);
    text(lg.x(kc), lg.y(kc) - 0.35, 'straightened', 'HorizontalAlignment', 'center');
end
end


function draw_events(out)
% Mark where each caution, stop, lateral stop or resume event was given.
for i = 1:numel(out.event_log)
    e = out.event_log(i);
    switch e.type
        case {'stop', 'lat_stop'}, c = [0.85 0 0];
        case 'resume',             c = [0 0.65 0];
        otherwise,                 c = [1 0.6 0];
    end
    plot(e.x, e.y, 'o', 'MarkerFaceColor', c, 'MarkerEdgeColor', 'k', 'MarkerSize', 8);
    dy = 0.6;  if strcmp(e.type, 'resume'), dy = 1.1; end      % keep labels apart at the lateral stop
    text(e.x, e.y + dy, sprintf('%s event', strrep(e.type, '_', ' ')), 'HorizontalAlignment', 'center');
end
end


function legend_entries()
% Legend in drawing order (first object is the platform fill).
legend({'platform (2.74 m wide)', 'wall', 'platform face', 'platform centreline', 'rangers L1-L4', 'LiDAR post', ...
        'lat caution', 'lat stop', 'rear caution', 'rear stop', ...
        'container at start', 'container at end', 'rear-corner path (near side)'}, ...
       'Location', 'eastoutside');
end
