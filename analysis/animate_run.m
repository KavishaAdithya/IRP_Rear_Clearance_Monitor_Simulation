function fig = animate_run(out, p, opts)
% animate_run  Play one run back as a moving container with the lamp colour
%   changing (Guide §7, step 6: a by-eye check of the model).
%   Inputs: out from simulate_run; p; opts (all optional):
%     speed    playback speed-up, default 10 (10 s of run in 1 s)
%     every    draw every n-th logged step, default 10 (0.1 s)
%     visible  show the window, default true (false for a headless test)
%     file     PNG name: the last frame is saved there (default none)
%   Output: figure handle. Plan view: wall, platform, rangers, LiDAR post,
%   the container outline at the current step, the rear-corner path so far,
%   and a lamp disc in the lamp colour (flashing as in CA2 Table 09). The
%   title shows time, speed, true gaps and the lamp state.
if nargin < 3, opts = struct(); end
if ~isfield(opts, 'speed'),   opts.speed = 10; end
if ~isfield(opts, 'every'),   opts.every = 10; end
if ~isfield(opts, 'visible'), opts.visible = true; end
if ~isfield(opts, 'file'),    opts.file = ''; end
lg = out.log;  run = out.run;  bay = bay_geometry(p);  LP = p.lamp;
vis = 'off';  if opts.visible, vis = 'on'; end
if all(isnan(lg.lamp)), lamp = LP.OFF * ones(size(lg.t)); else, lamp = lg.lamp; end
names = containers.Map(num2cell([LP.OFF, LP.CLEAR, LP.LAT_CAUTION, LP.REAR_CAUTION, ...
                                 LP.LAT_STOP, LP.REAR_STOP, LP.DEGRADED]), ...
                       {'dark', 'clear', 'lateral caution', 'rear caution', ...
                        'lateral stop', 'rear stop', 'degraded'});

g0 = container_geometry(state_at(lg, 1), run.L, p);
x_end = max([g0.outline(:, 1); bay.wall_x(2)]) + 0.5;
y_top = max([g0.outline(:, 2); bay.platform_y_range(2)]) + 1.5;
x_min = bay.platform_x - 1.0;

fig = figure('Visible', vis, 'Position', [100 100 1100 420]);
hold on;  axis equal;  box on;  grid on;
xlim([x_min, x_end]);  ylim([-0.3, y_top]);
xlabel('x along wall from platform face (m)');  ylabel('y out from wall (m)');
y0 = bay.platform_y_range(1);  y1 = bay.platform_y_range(2);  x1 = bay.platform_x;
fill([x_min x1 x1 x_min], [y0 y0 y1 y1], [0.8 0.8 0.8], 'EdgeColor', 'none');
plot([x_min bay.wall_x(2)], bay.wall_y, 'k-', 'LineWidth', 3);
plot([x1 x1], [y0 y1], 'k-', 'LineWidth', 2);
plot(bay.rng_x, bay.rng_y, 'ks', 'MarkerFaceColor', 'y', 'MarkerSize', 7);
plot(bay.lid_x, bay.lid_y, 'kd', 'MarkerFaceColor', 'c', 'MarkerSize', 8);
plot([x1 x_end], p.thr.lat_stop * [1 1], '-.', 'Color', [0.85 0 0]);
plot(x1 + p.thr.rear_stop * [1 1], [0 y_top], ':', 'Color', [0.85 0 0], 'LineWidth', 1.5);
h_box  = plot(g0.outline(:, 1), g0.outline(:, 2), 'b-', 'LineWidth', 1.8);
h_path = plot(lg.x(1), lg.y(1), 'k-', 'LineWidth', 1.2);
xl = x_end - 1.0;  yl = y_top - 0.7;                % lamp disc position (drawing only)
h_lamp = plot(xl, yl, 'o', 'MarkerSize', 22, 'MarkerEdgeColor', 'k', ...
              'MarkerFaceColor', lamp_colour(lamp(1), p, lg.t(1)));
text(xl, yl - 0.6, 'lamp', 'HorizontalAlignment', 'center');

ks = unique([1:opts.every:numel(lg.t), numel(lg.t)]);
for k = ks
    g = container_geometry(state_at(lg, k), run.L, p);
    set(h_box, 'XData', g.outline(:, 1), 'YData', g.outline(:, 2));
    set(h_path, 'XData', lg.x(1:k), 'YData', lg.y(1:k));
    set(h_lamp, 'MarkerFaceColor', lamp_colour(lamp(k), p, lg.t(k)));
    nm = 'dark';  if isKey(names, lamp(k)), nm = names(lamp(k)); end
    title(sprintf('t = %5.1f s   v = %.2f km/h   rear gap %.2f m   lateral gap %.3f m   lamp: %s', ...
                  lg.t(k), 3.6 * lg.v(k), lg.rear_gap(k), lg.lat_gap(k), nm));
    if opts.visible
        drawnow;
        pause(opts.every * p.sim.dt / opts.speed);
    end
end
hold off;
if ~isempty(opts.file)
    set(h_lamp, 'MarkerFaceColor', lamp_colour(lamp(end), p));   % saved frame: lamp drawn steady
    print(fig, opts.file, '-dpng', '-r120');
end
end


function s = state_at(lg, k)
% Rebuild the state struct from one log row.
s = struct('x', lg.x(k), 'y', lg.y(k), 'psi', lg.psi(k), 'gamma', lg.gamma(k));
end
